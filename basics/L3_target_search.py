# L3_target_search.py
# SCUTTLE searches for balloons, then:
#   1) centers it HORIZONTALLY by turning the wheels,
#   2) centers it VERTICALLY with the pitch motor (same pitch.track() step as test_pitch_tracking.py),
#   3) announces its color,
#   4) RED only (FIRE_COLORS): keeps it centered for FIRE_HOLD_TIME seconds in a row, then fires the trigger,
#   5) holds still for ANNOUNCE_PAUSE seconds and goes looking for the next one.
# RED (REPEAT_COLORS) is never "done": after each shot the robot ignores red for AFTER_FIRE_IGNORE
# seconds (so it turns away from the balloon it just shot) and then keeps hunting for more red.
# GREEN and YELLOW are found once each. Stop the robot with Ctrl-C.
# Before searching, the robot drives START_PATH (L3_path_drive.py), going around the OBSTACLE if it's
# in the way. Set START_PATH_ENABLED = False to skip straight to the search.
# All settings and HSV colors are in target_config.py.
#
# Search is "turn a little, stop, look" so the camera gets sharp, current frames.
# If a target is lost (even after a short glimpse) the robot turns back toward where it
# was last seen (REACQUIRE) before going back to the normal search.

import threading
import cv2
import numpy as np
from time import sleep, time

import L2_speed_control as sc
import L2_inverse_kinematics as ik
import L2_kinematics as kin
import target_config as cfg
from turret_pitch import Pitch      # import AFTER the L2_ modules (they set the GPIO mode)
from turret_trigger import Trigger
import L3_path_drive as path

SEARCH, CENTER, REACQUIRE = "SEARCH", "CENTER", "REACQUIRE"
KERNEL = np.ones((5, 5), np.uint8)


def getIp():
    """Same helper as your tracking code, used only as a camera fallback."""
    try:
        import netifaces as ni
    except ImportError:
        return 0
    for interface in ni.interfaces()[1:]:
        try:
            return ni.ifaddresses(interface)[ni.AF_INET][0]['addr']
        except KeyError:
            continue
    return 0


class LatestFrameCamera:
    """Reads the camera in a background thread and keeps ONLY the newest frame.
    Without this, OpenCV hands back old buffered frames, so the robot reacts to where the
    target WAS (the 'lag' that makes it overshoot)."""

    def __init__(self):
        cam = cv2.VideoCapture(0)
        if not cam.isOpened():
            ip = getIp()
            if not ip:
                print("Failed to open camera and failed to get IP for stream")
                exit()
            cam = cv2.VideoCapture('http://' + ip + ':8090/?action=stream')
        cam.set(3, cfg.SIZE_W)
        cam.set(4, cfg.SIZE_H)
        cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)     # ignored by some backends; the thread handles the rest
        self.cam = cam
        self.lock = threading.Lock()
        self.frame, self.stamp, self.count = None, 0.0, 0
        self.ok, self.running = True, True
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self):
        fails = 0
        while self.running:
            ret, image = self.cam.read()
            if not ret:
                fails += 1
                if fails > 50:          # ~no frames for a while: report failure
                    self.ok = False
                    return
                sleep(0.01)
                continue
            fails = 0
            with self.lock:
                self.frame, self.stamp, self.count = image, time(), self.count + 1

    def read(self):
        """Returns (frame, capture_time, frame_number). frame is None until the first one arrives."""
        with self.lock:
            return self.frame, self.stamp, self.count

    def release(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cam.release()


def find_target(hsv, target):
    """Return (area, angle, vangle) of the largest blob of this color, or None.
    angle  = horizontal offset from image center in radians (+ = right of center)
    vangle = vertical offset from image center in radians (+ = below center)"""
    mask = None
    for lo, hi in target["ranges"]:
        m = cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = m if mask is None else cv2.bitwise_or(mask, m)

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)    # remove noise
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)   # fill holes
    cnts = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    if not cnts:
        return None

    c = max(cnts, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < cfg.MIN_AREA:
        return None

    x, y, w, h = cv2.boundingRect(c)
    angle = round((((x + 0.5 * w) / hsv.shape[1]) - 0.5) * cfg.FOV, 3)
    vangle = round((((y + 0.5 * h) / hsv.shape[0]) - 0.5) * cfg.FOV_V, 3)
    return area, angle, vangle


def describe_view(hsv, label):
    """One line showing every color the camera currently sees (for DEBUG_VISION).
    x = left/right offset (- = left, + = right), y = up/down offset (- = above, + = below), in radians."""
    parts = []
    for t in cfg.TARGETS:
        r = find_target(hsv, t)
        if r:
            area, angle, vangle = r
            parts.append("%s area %4d x %+.2f y %+.2f" % (t["name"], area, angle, vangle))
        else:
            parts.append("%s ---" % t["name"])
    return "[%-12s] %s" % (label, " | ".join(parts))


def best_candidate(hsv, candidates):
    """Of the given targets, return (target, angle) for the biggest blob, or None."""
    best = None
    for t in candidates:
        result = find_target(hsv, t)
        if result and (best is None or result[0] > best[0]):
            best = (result[0], t, result[1])
    return (best[1], best[2]) if best else None


def reset_wheel_pid():
    """Clear the wheel PID's integral term. L2_speed_control never resets it, so after spinning
    it keeps pushing in the old direction and the robot coasts past the target."""
    sc.u_integral = np.zeros(2)


def stop_wheels():
    sc.driveOpenLoop(np.array([0., 0.]))
    reset_wheel_pid()


def turn(rotation, wheel_measured):
    """Turn in place. rotation = chassis turn rate in rad/s (+ = left / counter-clockwise)."""
    wheel_speed = ik.getPdTargets(np.array([0, rotation]))
    sc.driveClosedLoop(wheel_speed, wheel_measured, 0)


def sign(x):
    return 1.0 if x > 0 else -1.0


def should_fire(name, trigger):
    """Only colors listed in FIRE_COLORS (RED) get shot, and only if the trigger is enabled."""
    return trigger is not None and name in cfg.FIRE_COLORS


def fire_at(name, trigger):
    """Called after a FIRE_COLORS balloon has stayed centered for FIRE_HOLD_TIME seconds."""
    print("*" * 30)
    print("  FIRING at %s BALLOON" % name)
    print("*" * 30)
    trigger.fire(cfg.TRIGGER_SHOTS)


def main():
    camera = LatestFrameCamera()
    pitch = Pitch() if cfg.PITCH_ENABLED else None
    print("Pitch motor:", pitch.describe() if pitch else "DISABLED (PITCH_ENABLED = False)")
    trigger = Trigger() if cfg.TRIGGER_ENABLED else None
    print("Trigger servo:", "GPIO %d" % cfg.TRIGGER_PIN if trigger else "DISABLED (TRIGGER_ENABLED = False)")

    remaining = list(cfg.TARGETS)       # colors not found yet
    state = SEARCH
    locked = None                       # the color currently being centered
    centered_count = 0                  # frames in a row both axes have been done
    lost_count = 0
    started = 0.0                       # when centering on this target began
    last_angle = 0.0                    # where the target was last seen (horizontal, radians)
    last_frame = -1                     # number of the last frame processed
    last_rotation = 0.0                 # last turn command; 0 = robot was holding still
    aiming = False                      # True after a RED balloon is announced: hold it centered, then fire
    aim_started = 0.0                   # when aiming began (for AIM_TIMEOUT)
    centered_since = None               # when the target became centered on both axes (None = not centered)
    ignore_until = {}                   # color name -> time until which that color is ignored while searching
    shots_fired = 0                     # red balloons fired at so far

    def finish_target():
        """Done with the locked balloon: one-time colors are crossed off, repeat colors (RED) stay
        on the list but are ignored for AFTER_FIRE_IGNORE s so the robot turns away from this one."""
        if locked["name"] in cfg.REPEAT_COLORS:
            ignore_until[locked["name"]] = time() + cfg.AFTER_FIRE_IGNORE
        else:
            remaining.remove(locked)
        print("Looking for: %s" % ", ".join(t["name"] for t in remaining))

    # SEARCH sub-phases: "turn" for SEARCH_STEP_TIME, then "look" (stopped) for SEARCH_LOOK_TIME
    phase, phase_end = "look", time() + cfg.SEARCH_LOOK_TIME
    reacquire_dir, reacquire_end = 0.0, 0.0

    try:
        if cfg.START_PATH_ENABLED:
            path.run_start_path(camera, pitch)     # drive the start path (and around the obstacle)

        stop_wheels()
        print("Searching for: %s" % ", ".join(t["name"] for t in remaining))
        while remaining:
            sleep(cfg.LOOP_DELAY)
            if pitch:
                pitch.service()         # keeps the pitch position estimate up to date
            if not camera.ok:
                print("Failed to retrieve image!")
                break

            image, stamp, count = camera.read()
            if image is None or count == last_frame:
                continue                # no new frame yet: don't act on the same picture twice
            last_frame = count
            now = time()

            hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
            wheel_measured = kin.getPdCurrent()

            if cfg.DEBUG_VISION and count % max(1, cfg.DEBUG_EVERY) == 0:
                label = "SEARCH-" + phase if state == SEARCH else state
                if state != SEARCH and locked:
                    label += " " + locked["name"]
                print(describe_view(hsv, label))

            # ---------------- SEARCH: turn a little, stop, look ----------------
            if state == SEARCH:
                active = [t for t in remaining if ignore_until.get(t["name"], 0) <= now]
                candidates = active if cfg.SEARCH_ORDER == "any" else active[:1]
                # Any sighting counts, even a glimpse while turning: stop right away and center it.
                seen = best_candidate(hsv, candidates)
                if seen:
                    stop_wheels()
                    locked, last_angle = seen
                    last_rotation = cfg.SEARCH_TURN if phase == "turn" else 0.0   # was it moving?
                    print("Spotted %s at angle %.2f. Centering..." % (locked["name"], last_angle))
                    state, centered_count, lost_count, started = CENTER, 0, 0, now
                    aiming, centered_since = False, None
                    continue

                if now >= phase_end:    # switch between turning and looking
                    if phase == "turn":
                        stop_wheels()
                        phase, phase_end = "look", now + cfg.SEARCH_LOOK_TIME
                    else:
                        reset_wheel_pid()
                        phase, phase_end = "turn", now + cfg.SEARCH_STEP_TIME
                if phase == "turn":
                    turn(cfg.SEARCH_TURN, wheel_measured)
                continue

            # ---------------- REACQUIRE: turn back toward where the target was last seen ----------------
            if state == REACQUIRE:
                result = find_target(hsv, locked)
                if result:
                    stop_wheels()
                    print("Found %s again. Centering..." % locked["name"])
                    last_angle, last_rotation = result[1], reacquire_dir
                    state, centered_count, lost_count = CENTER, 0, 0
                    continue
                if now > reacquire_end:
                    stop_wheels()
                    print("Couldn't find %s again. Searching." % locked["name"])
                    aiming, centered_since = False, None
                    state, phase, phase_end = SEARCH, "look", now + cfg.SEARCH_LOOK_TIME
                    continue
                turn(reacquire_dir, wheel_measured)
                continue

            # ---------------- CENTER: horizontal (wheels), then vertical (pitch) ----------------
            result = find_target(hsv, locked)
            if result is None:                      # target not visible in this frame
                lost_count += 1
                centered_since = None               # lost sight: the hold timer starts over
                stop_wheels()
                if pitch:
                    pitch.stop()
                if lost_count > cfg.LOST_FRAMES:
                    # If the robot was turning, it most likely coasted PAST the target (camera lag),
                    # so turn back the opposite way. If it was holding still, turn toward the side
                    # of the image the target was last seen on (angle > 0 = right -> turn right).
                    if last_rotation != 0:
                        reacquire_dir = -sign(last_rotation) * cfg.REACQUIRE_TURN
                    else:
                        reacquire_dir = -sign(last_angle) * cfg.REACQUIRE_TURN
                    reacquire_end = now + cfg.REACQUIRE_TIME
                    print("Lost %s. Turning back %s to find it."
                          % (locked["name"], "right" if reacquire_dir < 0 else "left"))
                    state = REACQUIRE
                continue
            lost_count = 0
            _, angle, vangle = result
            last_angle = angle

            if abs(angle) >= cfg.ANGLE_MARGIN:      # 1) not centered left/right: turn the wheels
                if pitch:
                    pitch.stop()
                rotation = float(np.clip(-cfg.TURN_GAIN * angle, -cfg.CENTER_MAX_TURN, cfg.CENTER_MAX_TURN))
                if rotation * last_rotation < 0:
                    reset_wheel_pid()           # overshot: drop the push in the old direction
                last_rotation = rotation
                turn(rotation, wheel_measured)
                centered_count = 0
                centered_since = None
                print("Turning | angle:", angle)
            else:                                   # 2) centered left/right: now use the pitch motor
                stop_wheels()
                last_rotation = 0.0
                status = pitch.track(vangle) if pitch else "centered"
                # "moving" = still tilting. "centered" or "limit" (can't tilt further) = done.
                centered_count = 0 if status == "moving" else centered_count + 1
                if status == "moving":
                    centered_since = None
                elif centered_since is None:
                    centered_since = now            # just became centered on both axes
                print("Pitching | vertical error:", vangle, "|", status,
                      "| position: %.2f" % pitch.position if pitch else "")

            # ---------------- AIMING (RED only): stay centered FIRE_HOLD_TIME s in a row, then fire ----------------
            if aiming:
                held = now - centered_since if centered_since is not None else 0.0
                if held >= cfg.FIRE_HOLD_TIME:
                    stop_wheels()
                    if pitch:
                        pitch.stop()
                    fire_at(locked["name"], trigger)
                    shots_fired += 1
                    print("Red balloons fired at so far: %d" % shots_fired)
                elif now - aim_started > cfg.AIM_TIMEOUT:
                    stop_wheels()
                    if pitch:
                        pitch.stop()
                    print("Couldn't hold %s centered for %.1f s within %.0f s. NOT firing; moving on."
                          % (locked["name"], cfg.FIRE_HOLD_TIME, cfg.AIM_TIMEOUT))
                else:
                    print("Aiming at %s | centered for %.1f / %.1f s" % (locked["name"], held, cfg.FIRE_HOLD_TIME))
                    continue
                # fired (or gave up): hold still, then search for the next balloon
                sleep(cfg.ANNOUNCE_PAUSE)
                aiming, centered_since = False, None
                finish_target()
                state, phase, phase_end = SEARCH, "turn", time() + cfg.SEARCH_STEP_TIME
                reset_wheel_pid()
                continue

            timed_out = now - started > cfg.CENTER_TIMEOUT
            if centered_count < cfg.CENTER_FRAMES and not timed_out:
                continue

            # ---------------- Centered: announce, hold still, then keep searching ----------------
            stop_wheels()
            if pitch:
                pitch.stop()
            if timed_out:
                print("Couldn't fully center it in %.0f s; identifying it anyway." % cfg.CENTER_TIMEOUT)
            print("=" * 30)
            print("  I SEE: %s BALLOON" % locked["name"])
            print("=" * 30)
            if should_fire(locked["name"], trigger):
                # RED: keep tracking it; fire only after it stays centered for FIRE_HOLD_TIME seconds
                print("%s is a target. Holding it centered for %.1f s before firing..."
                      % (locked["name"], cfg.FIRE_HOLD_TIME))
                aiming, aim_started = True, now
                continue
            print("%s is not a target. Not firing." % locked["name"])
            sleep(cfg.ANNOUNCE_PAUSE)

            finish_target()
            state, phase, phase_end = SEARCH, "turn", time() + cfg.SEARCH_STEP_TIME
            reset_wheel_pid()

        print("All targets found!" if not remaining else "Stopped early.")

    except KeyboardInterrupt:
        print("Stopped. Red balloons fired at: %d" % shots_fired)

    finally:
        stop_wheels()
        if pitch:
            pitch.cleanup()
        if trigger:
            trigger.cleanup()
        camera.release()
        print("Exiting target search.")


if __name__ == '__main__':
    main()