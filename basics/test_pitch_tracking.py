# test_pitch_tracking.py
# Pitch-only test, based on L3_color_tracking.py: the camera finds the colored target and the
# turret PITCH motor tilts up/down until the target is centered vertically.
# NO WHEEL CODE IS IMPORTED, so the robot will not drive or turn.
#
# Settings used (all in target_config.py): the target's HSV ranges (TARGETS), MIN_AREA,
# FOV_V, PITCH_MARGIN, PITCH_GAIN, PITCH_MIN_SPEED, PITCH_MAX_SPEED, pins, and limit switches.
#
# Before running, place the barrel where PITCH_START_POSITION says (default: mid-travel).
# Run:  python3 test_pitch_tracking.py      (Ctrl-C to stop)

import cv2
import numpy as np
from time import sleep

import target_config as cfg
from turret_pitch import Pitch, pitch_command

TARGET_NAME = "RED"     # Which entry of TARGETS in target_config.py to track
IMPORT_WHEEL_CODE = False  # True: load the wheel modules and send them a ZERO-speed command every loop
                           # (the wheels do NOT move). Use it to check whether the wheel code
                           # interferes with the pitch pins. Compare against False.
DRY_RUN     = False     # True: only print what the motor WOULD do (motor stays off).
                        # Handy for checking detection and direction before moving anything.


def getIp():
    """Same helper as L3_color_tracking.py, used only as a camera fallback."""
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


def main():
    target = next((t for t in cfg.TARGETS if t["name"] == TARGET_NAME), None)
    if target is None:
        print("No target named '%s' in target_config.py TARGETS." % TARGET_NAME)
        return

    camera = open_camera()
    kernel = np.ones((5, 5), np.uint8)

    sc = None
    if IMPORT_WHEEL_CODE:
        import L2_speed_control as sc       # imported BEFORE Pitch(), exactly like the search script
        print("Wheel code loaded (sending zero-speed commands only).")

    pitch = None
    try:
        if not DRY_RUN:
            pitch = Pitch()     # the motor does not move at startup
            print("Assuming the barrel starts at %.0f%% of its travel (0%% = top)."
                  % (100 * cfg.PITCH_START_POSITION))

        print("Tracking %s with the pitch motor only. Ctrl-C to stop." % TARGET_NAME)

        while True:
            sleep(cfg.LOOP_DELAY)

            if pitch:
                pitch.service()     # keep the position estimate current and enforce limits
            if sc:
                sc.driveOpenLoop(np.array([0., 0.]))    # zero speed: same call the search script makes

            ret, image = camera.read()                      # Get image from camera
            if not ret:
                print("Failed to retrieve image!")
                break

            image = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)  # Convert image to HSV
            height = image.shape[0]

            mask = None                                     # Find all pixels in color range
            for lo, hi in target["ranges"]:
                m = cv2.inRange(image, np.array(lo), np.array(hi))
                mask = m if mask is None else cv2.bitwise_or(mask, m)

            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)    # remove noise
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)   # fill holes
            cnts = cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL,
                                    cv2.CHAIN_APPROX_SIMPLE)[-2]     # closed shapes in image

            c = max(cnts, key=cv2.contourArea) if cnts else None     # largest target area
            if c is None or cv2.contourArea(c) < cfg.MIN_AREA:
                print("No target")
                if pitch:
                    pitch.stop()
                continue

            x, y, w, h = cv2.boundingRect(c)
            center_y = y + 0.5 * h
            vangle = round(((center_y / height) - 0.5) * cfg.FOV_V, 3)   # + = below center

            if pitch is None:       # dry run: only report what the motor WOULD do
                if abs(vangle) < cfg.PITCH_MARGIN:
                    print("Centered! | Vertical error:", vangle)
                else:
                    print("Vertical error:", vangle, "| Pitch command:", round(pitch_command(vangle)),
                          "(+up/-down) | dry run")
                continue

            status = pitch.track(vangle)    # the shared pitch-tracking step
            if status == "centered":
                print("Centered! | Vertical error:", vangle)
            else:
                print("Vertical error:", vangle, "| Pitch command:", round(pitch.requested),
                      "(+up/-down) |", "moving" if status == "moving" else "AT LIMIT (stopped)",
                      "| Position: %.2f" % pitch.position)

    except KeyboardInterrupt:       # catch Ctrl-C and exit cleanly
        pass

    finally:
        if pitch:
            pitch.cleanup()
        camera.release()
        print("Exiting pitch test.")


if __name__ == '__main__':
    main()