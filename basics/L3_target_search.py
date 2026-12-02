# L3_target_search.py
# SCUTTLE spins until it sees a balloon, then:
#   1) centers it HORIZONTALLY by turning the wheels,
#   2) centers it VERTICALLY with the pitch motor (same pitch.track() step as test_pitch_tracking.py),
#   3) announces its color, holds still for ANNOUNCE_PAUSE seconds, and goes looking for the next one.
# All settings and HSV colors are in target_config.py.

import cv2
import numpy as np
from time import sleep, time

import L2_speed_control as sc
import L2_inverse_kinematics as ik
import L2_kinematics as kin
import target_config as cfg
from turret_pitch import Pitch, pitch_command      # import AFTER the L2_ modules (they set the GPIO mode)

SEARCH, CENTER = "SEARCH", "CENTER"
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


def open_camera():
    camera = cv2.VideoCapture(0)
    if not camera.isOpened():
        ip = getIp()
        if not ip:
            print("Failed to open camera and failed to get IP for stream")
            exit()
        camera = cv2.VideoCapture('http://' + ip + ':8090/?action=stream')
    camera.set(3, cfg.SIZE_W)
    camera.set(4, cfg.SIZE_H)
    return camera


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


def best_candidate(hsv, candidates):
    """Of the given targets, return the one with the biggest blob (or None)."""
    best = None
    for t in candidates:
        result = find_target(hsv, t)
        if result and (best is None or result[0] > best[0]):
            best = (result[0], t)
    return best[1] if best else None


def stop_wheels():
    sc.driveOpenLoop(np.array([0., 0.]))


def turn(rotation, wheel_measured):
    """Turn in place (same [forward, rotation] command as your original tracking code)."""
    wheel_speed = ik.getPdTargets(np.array([0, rotation]))
    sc.driveClosedLoop(wheel_speed, wheel_measured, 0)


def on_target_centered(name):
    """Called once when a balloon is centered. Put the flywheel/feeder code here.
    The robot then holds still for ANNOUNCE_PAUSE seconds."""
    pass


def main():
    camera = open_camera()
    pitch = Pitch() if cfg.PITCH_ENABLED else None
    print("Pitch motor:", pitch.describe() if pitch else "DISABLED (PITCH_ENABLED = False)")

    remaining = list(cfg.TARGETS)       # colors not found yet
    state = SEARCH
    locked = None                       # the color currently being centered
    centered_count = 0                  # frames in a row the vertical centering has been done
    lost_count = 0
    started = 0.0

    print("Searching for: %s" % ", ".join(t["name"] for t in remaining))

    try:
        while remaining:
            sleep(cfg.LOOP_DELAY)
            if pitch:
                pitch.service()         # keeps the pitch position estimate up to date

            ret, image = camera.read()
            if not ret:
                print("Failed to retrieve image!")
                break
            hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
            wheel_measured = kin.getPdCurrent()

            # ---------------- SEARCH: spin until a balloon is seen ----------------
            if state == SEARCH:
                candidates = remaining if cfg.SEARCH_ORDER == "any" else remaining[:1]
                locked = best_candidate(hsv, candidates)
                if locked:
                    print("Spotted a target. Centering...")
                    state, centered_count, lost_count, started = CENTER, 0, 0, time()
                else:
                    turn(cfg.SEARCH_TURN, wheel_measured)
                continue

            # ---------------- CENTER: horizontal first, then vertical ----------------
            result = find_target(hsv, locked)
            if result is None:                      # balloon not visible this frame
                lost_count += 1
                stop_wheels()
                if pitch:
                    pitch.stop()
                if lost_count > cfg.LOST_FRAMES:
                    print("Lost the target. Searching again.")
                    state = SEARCH
                continue
            lost_count = 0
            _, angle, vangle = result

            if abs(angle) >= cfg.ANGLE_MARGIN:      # 1) not centered left/right: turn the wheels
                if pitch:
                    pitch.stop()
                turn(-cfg.TURN_GAIN * angle, wheel_measured)
                centered_count = 0
                print("Turning | angle:", angle)
            else:                                   # 2) centered left/right: now use the pitch motor
                stop_wheels()
                status = pitch.track(vangle) if pitch else "centered"
                # "moving" = still tilting. "centered" or "limit" (can't tilt further) = done.
                centered_count = 0 if status == "moving" else centered_count + 1
                print("Pitching | vertical error:", vangle, "|", status,
                      "| position: %.2f" % pitch.position if pitch else "")

            timed_out = time() - started > cfg.CENTER_TIMEOUT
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
            on_target_centered(locked["name"])
            sleep(cfg.ANNOUNCE_PAUSE)

            remaining.remove(locked)
            state = SEARCH
            if remaining:
                print("Looking for: %s" % ", ".join(t["name"] for t in remaining))

        print("All targets found!" if not remaining else "Stopped early.")

    except KeyboardInterrupt:
        pass

    finally:
        stop_wheels()
        if pitch:
            pitch.cleanup()
        camera.release()
        print("Exiting target search.")


if __name__ == '__main__':
    main()