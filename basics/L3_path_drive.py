# L3_path_drive.py
# Start-up path for SCUTTLE: drive a pre-set path (START_PATH in target_config.py) before the balloon
# search starts. While driving forward, the camera watches for the OBSTACLE color. If the obstacle is
# big enough (close) and in the robot's way, the robot:
#     backs up -> turns to the side -> drives sideways past it -> turns back -> drives past it ->
#     turns back toward the path -> drives back onto the path line -> faces the original direction
# and then finishes the rest of that path segment.
#
# Distances and angles come from the wheel encoders (L1_encoder + L2_kinematics.phiTravels), the same
# encoders the speed control uses. Odometry keeps track of the robot's x, y and heading, so turns are
# made to absolute headings and the "rest of the segment" is measured to the original end point.
#
# Run on its own for testing:
#   python3 L3_path_drive.py          -> drive START_PATH (with obstacle avoidance), then stop
#   python3 L3_path_drive.py odom     -> motors OFF: push the robot by hand and watch x, y, heading
#                                        (use this to check ODOM_DIST_SCALE and ODOM_TURN_SCALE)

import sys
import threading
import numpy as np
import cv2
from time import sleep, time

import L1_encoder as enc
import L2_kinematics as kin
import L2_inverse_kinematics as ik
import L2_speed_control as sc
import target_config as cfg

KERNEL = np.ones((5, 5), np.uint8)


def wrap(angle):
    """Wrap an angle to -pi..pi."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


# ---------------------------------------------------------------------------------------------
# Odometry: wheel encoders -> robot x, y, heading
# ---------------------------------------------------------------------------------------------
class Odometry:
    """Reads both wheel encoders ~100 times a second in a background thread and adds up how far the
    robot has moved. x, y in meters (x = forward at start), heading in radians (+ = left/CCW).
    Stop it (stop()) before other code reads the encoders, so the I2C bus isn't shared."""

    MAX_WHEEL_STEP_DEG = 30.0   # a bigger jump between reads is a bad encoder read, not real motion
    PERIOD = 0.02               # seconds between reads (50 per second)

    def __init__(self):
        self.x = self.y = self.heading = self.distance = 0.0
        self.lock = threading.Lock()
        self.running = True
        self.bad_reads = 0
        self.failed = {"LEFT": 0, "RIGHT": 0}       # I2C reads that errored, per encoder
        self.jumps = 0                              # reads that worked but jumped impossibly far
        self.prev = None
        while self.prev is None:
            self.prev = self._read_both()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _read_one(self, address, name):
        """One encoder angle in degrees, or None if the I2C read failed. (L1_encoder turns a failed
        read into 0 degrees, which looks like a real jump, so odometry reads the bus itself.)"""
        for _ in range(2):                          # one quick retry
            try:
                b = enc.bus.read_i2c_block_data(address, 0xFE, 2)
                return ((b[0] << 6) | (b[1] & 0x3F)) * 360.0 / 2**14
            except OSError:
                sleep(0.001)
        self.failed[name] += 1
        return None

    def _read_both(self):
        left = self._read_one(enc.encL, "LEFT")
        right = self._read_one(enc.encR, "RIGHT")
        if left is None or right is None:
            return None
        return np.array([360.0 - left, right])     # left is inverted, same as L1_encoder

    def _run(self):
        while self.running:
            sleep(self.PERIOD)
            now = self._read_both()
            if now is None:
                self.bad_reads += 1                 # a read failed; try again next time
                continue
            wheel_deg = kin.phiTravels(self.prev, now)          # [left, right] wheel travel, degrees
            if np.any(np.abs(wheel_deg) > self.MAX_WHEEL_STEP_DEG):
                self.bad_reads += 1                 # garbage value: skip it, and resync to it if it
                self.jumps += 1                     # repeats (so one real jump can't freeze odometry)
                if getattr(self, "_last_jump", None) is not None and np.allclose(now, self._last_jump, atol=2):
                    self.prev, self._last_jump = now, None
                else:
                    self._last_jump = now
                continue
            self._last_jump = None
            self.prev = now
            d_left, d_right = np.radians(wheel_deg) * kin.R     # meters each wheel rolled
            ds = (d_left + d_right) / 2 * cfg.ODOM_DIST_SCALE
            dth = (d_right - d_left) / (2 * kin.L) * cfg.ODOM_TURN_SCALE
            with self.lock:
                mid = self.heading + dth / 2
                self.x += ds * np.cos(mid)
                self.y += ds * np.sin(mid)
                self.heading += dth
                self.distance += abs(ds)

    def pose(self):
        with self.lock:
            return self.x, self.y, self.heading

    def stop(self):
        self.running = False
        self.thread.join(timeout=0.5)


# ---------------------------------------------------------------------------------------------
# Obstacle detection (same idea as the balloon colors: HSV ranges -> biggest blob)
# ---------------------------------------------------------------------------------------------
def find_obstacle(image):
    """Return (area, angle) of the biggest OBSTACLE-colored blob, or None.
    angle = left/right offset from image center in radians (+ = right)."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = None
    for lo, hi in cfg.OBSTACLE["ranges"]:
        m = cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = m if mask is None else cv2.bitwise_or(mask, m)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
    cnts = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < cfg.MIN_AREA:
        return None
    x, y, w, h = cv2.boundingRect(c)
    angle = (((x + 0.5 * w) / hsv.shape[1]) - 0.5) * cfg.FOV
    return area, angle


# ---------------------------------------------------------------------------------------------
# Path driving
# ---------------------------------------------------------------------------------------------
class PathDriver:
    def __init__(self, camera=None, pitch=None):
        self.camera = camera            # LatestFrameCamera from L3_target_search (None = no obstacle checks)
        self.pitch = pitch
        self.odom = Odometry()
        self.last_frame = -1
        self.obstacle_count = 0
        self.last_obstacle_angle = 0.0
        self.last_print = 0.0

    # ---- low level ----
    def drive(self, forward, turn_rate):
        """forward in m/s, turn_rate in rad/s (+ = left)."""
        sc.driveOpenLoop(ik.getPdTargets(np.array([forward, turn_rate])))
        if self.pitch:
            self.pitch.service()

    def stop(self, settle=0.3):
        sc.driveOpenLoop(np.array([0., 0.]))
        sleep(settle)                   # let the robot stop rolling; odometry keeps counting meanwhile

    def status(self, label, force=False):
        now = time()
        if cfg.PATH_DEBUG and (force or now - self.last_print > 0.5):
            x, y, h = self.odom.pose()
            print("[PATH %-10s] x %+.2f m  y %+.2f m  heading %+6.1f deg" % (label, x, y, np.degrees(h)))
            self.last_print = now

    # ---- obstacle check ----
    def obstacle_ahead(self):
        """True once the obstacle has been seen big enough and in the way for OBSTACLE_CONFIRM_FRAMES
        new camera frames in a row."""
        if self.camera is None or not cfg.OBSTACLE_ENABLED:
            return False
        image, stamp, count = self.camera.read()
        if image is None or count == self.last_frame:
            return False
        self.last_frame = count
        found = find_obstacle(image)
        if cfg.PATH_DEBUG and found:
            print("    obstacle seen: area %5d (avoid at %d)  angle %+.2f"
                  % (found[0], cfg.OBSTACLE_TRIGGER_AREA, found[1]))
        if found and found[0] >= cfg.OBSTACLE_TRIGGER_AREA and abs(found[1]) <= cfg.OBSTACLE_PATH_ANGLE:
            self.obstacle_count += 1
            self.last_obstacle_angle = found[1]
        else:
            self.obstacle_count = 0
        return self.obstacle_count >= cfg.OBSTACLE_CONFIRM_FRAMES

    # ---- moves ----
    def turn_to(self, target_heading, label="turn"):
        """Turn in place to an absolute heading (radians, odometry frame)."""
        tol = np.radians(cfg.PATH_TURN_TOLERANCE_DEG)
        deadline = time() + 3.0 + abs(wrap(target_heading - self.odom.pose()[2])) / cfg.PATH_TURN_MIN_SPEED * 2
        while True:
            err = wrap(target_heading - self.odom.pose()[2])
            if abs(err) < tol:
                break
            if time() > deadline:
                print("PATH: turn timed out (%.1f deg left). Wheels stuck or encoders not reading?"
                      % np.degrees(err))
                break
            rate = np.clip(cfg.PATH_TURN_GAIN * abs(err), cfg.PATH_TURN_MIN_SPEED, cfg.PATH_TURN_SPEED)
            self.drive(0.0, np.sign(err) * rate)
            self.status(label)
            sleep(0.02)
        self.stop()
        self.status(label, force=True)

    def straight(self, distance, heading, label="forward", check_obstacles=False):
        """Drive `distance` meters (negative = backwards) along an absolute heading, holding that heading.
        Returns "done", "obstacle" (stopped because of an obstacle) or "timeout"."""
        x0, y0, _ = self.odom.pose()
        ux, uy = np.cos(heading), np.sin(heading)
        deadline = time() + abs(distance) / cfg.PATH_SLOW_SPEED + 3.0
        self.obstacle_count = 0
        result = "done"
        while True:
            x, y, h = self.odom.pose()
            progress = (x - x0) * ux + (y - y0) * uy        # meters along the heading
            remaining = distance - progress
            if remaining * np.sign(distance) <= 0.005:
                break
            if check_obstacles and distance > 0 and self.obstacle_ahead():
                result = "obstacle"
                break
            if time() > deadline:
                print("PATH: drive timed out with %.2f m left. Wheels stuck or encoders not reading?" % remaining)
                result = "timeout"
                break
            speed = cfg.PATH_SPEED if abs(remaining) > cfg.PATH_SLOW_ZONE else cfg.PATH_SLOW_SPEED
            correction = np.clip(cfg.HEADING_GAIN * wrap(heading - h),
                                 -cfg.HEADING_MAX_CORRECTION, cfg.HEADING_MAX_CORRECTION)
            self.drive(np.sign(remaining) * speed, correction)
            self.status(label)
            sleep(0.02)
        self.stop()
        self.status(label, force=True)
        return result

    def forward_leg(self, distance, heading):
        """One forward segment of the path, going around obstacles. The end point is fixed when the
        segment starts, so after a detour only the rest of the segment is driven."""
        x0, y0, _ = self.odom.pose()
        ux, uy = np.cos(heading), np.sin(heading)
        end_x, end_y = x0 + distance * ux, y0 + distance * uy
        avoids = 0
        while True:
            x, y, _ = self.odom.pose()
            remaining = (end_x - x) * ux + (end_y - y) * uy
            if remaining <= 0.01:
                return
            can_avoid = avoids < cfg.AVOID_MAX_PER_LEG
            result = self.straight(remaining, heading, "forward", check_obstacles=can_avoid)
            if result != "obstacle":
                return
            avoids += 1
            #self.go_around(heading, x0, y0)

    def go_around(self, heading, line_x, line_y):
        
        """Back up, sidestep, pass the obstacle, and come back onto the path line
        (the line through (line_x, line_y) along `heading`)."""
        if cfg.AVOID_SIDE == "left":
            s = 1.0
        elif cfg.AVOID_SIDE == "right":
            s = -1.0
        else:   # "auto": go around on the side away from the obstacle (obstacle right of center -> go left)
            s = 1.0 if self.last_obstacle_angle >= 0 else -1.0
        side = "LEFT" if s > 0 else "RIGHT"
        print("=" * 30)
        print("  OBSTACLE! Going around it on the %s" % side)
        print("=" * 30)

        side_heading = heading + s * np.pi / 2
        back_heading = heading - s * np.pi / 2
        ux, uy = np.cos(heading), np.sin(heading)

        def along():    # how far along the path line the robot is (meters)
            x, y, _ = self.odom.pose()
            return (x - line_x) * ux + (y - line_y) * uy

        # Where the obstacle's far side is, measured along the path from where it was spotted
        clear_point = along() + cfg.OBSTACLE_TRIGGER_DISTANCE_M + cfg.OBSTACLE_DEPTH_M + cfg.AVOID_CLEARANCE_M
        self.straight(-cfg.AVOID_BACKUP_M, heading, "back up")
        self.turn_to(side_heading, "turn out")
        self.straight(cfg.AVOID_SIDESTEP_M, side_heading, "sidestep")
        self.turn_to(heading, "turn")
        self.straight(max(0.0, clear_point - along()), heading, "pass")   # drive until past the obstacle
        self.turn_to(back_heading, "turn in")
        # how far we are off the path line, measured by odometry (not assumed)
        x, y, _ = self.odom.pose()
        offset = -(x - line_x) * np.sin(heading) + (y - line_y) * np.cos(heading)   # + = left of line
        self.straight(abs(offset), back_heading, "rejoin")
        self.turn_to(heading, "turn")
        print("Back on the path. Continuing.")

    def run(self, steps):
        """steps: list like [("forward", 1.0), ("right", 90), ("left", 45), ("back", 0.2)]
        Turns are relative to the previous planned heading, so small errors don't add up."""
        heading = self.odom.pose()[2]
        print("Start path: %s" % steps)
        for i, (kind, amount) in enumerate(steps, 1):
            print("Path step %d/%d: %s %s" % (i, len(steps), kind, amount))
            if kind == "forward":
                self.forward_leg(float(amount), heading)
            elif kind == "back":
                self.straight(-float(amount), heading, "back")
            elif kind in ("right", "left"):
                heading += np.radians(float(amount)) * (-1 if kind == "right" else 1)
                self.turn_to(heading, kind)
            else:
                print("PATH: unknown step %r (use forward, back, right, left). Skipping." % kind)
        self.stop(settle=0.1)
        x, y, h = self.odom.pose()
        print("Start path done at x %.2f m, y %.2f m, heading %.1f deg. Starting the search."
              % (x, y, np.degrees(h)))

    def close(self):
        """Stop the odometry thread (frees the encoders for the search's speed control)."""
        sc.driveOpenLoop(np.array([0., 0.]))
        self.odom.stop()


def run_start_path(camera=None, pitch=None):
    """Called by L3_target_search.py before the search starts."""
    driver = PathDriver(camera, pitch)
    try:
        driver.run(cfg.START_PATH)
    finally:
        driver.close()


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "odom":
        print("Motors OFF. Push the robot by hand. Ctrl-C to quit.")
        odom = Odometry()
        try:
            while True:
                x, y, h = odom.pose()
                print("x %+.3f m   y %+.3f m   heading %+7.1f deg   | read errors L %d  R %d  | jumps %d"
                      % (x, y, np.degrees(h), odom.failed["LEFT"], odom.failed["RIGHT"], odom.jumps))
                sleep(0.3)
        except KeyboardInterrupt:
            odom.stop()
    else:
        cam = None
        if cfg.OBSTACLE_ENABLED:
            from L3_target_search import LatestFrameCamera
            cam = LatestFrameCamera()
        try:
            run_start_path(cam)
        except KeyboardInterrupt:
            print("Stopped.")
        finally:
            sc.driveOpenLoop(np.array([0., 0.]))
            if cam:
                cam.release()