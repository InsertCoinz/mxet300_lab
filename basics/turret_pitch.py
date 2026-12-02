# turret_pitch.py
# Pitch motor driver (L298N channel A) with encoder-free position tracking.
#
# The motor does NOT move at startup. Position is estimated from run time, starting at
# PITCH_START_POSITION (where you place the barrel before launching the program):
#   position 0 = top, PITCH_TRAVEL_BUDGET = bottom, measured in seconds at PITCH_REF_SPEED.
# Only the BOTTOM is protected: downward motion stops at PITCH_TRAVEL_BUDGET (or at the optional
# bottom switch, USE_BOTTOM_SWITCH). There is NO upward limit. If the barrel keeps going up,
# the estimate just stays at 0, which re-zeroes it against the top.
#
# Convention: positive speed = UP, negative = DOWN (PITCH_DIRECTION fixes reversed wiring).
# Import your L2_ modules BEFORE creating a Pitch, so the GPIO pin mode is already set.
# Run this file directly (python3 turret_pitch.py) for a small down-then-up movement test.

import time
import RPi.GPIO as GPIO
import target_config as cfg

# BCM GPIO number -> physical header pin (used if your wheel code set GPIO.BOARD mode)
BCM_TO_BOARD = {
    2: 3, 3: 5, 4: 7, 5: 29, 6: 31, 7: 26, 8: 24, 9: 21, 10: 19, 11: 23, 12: 32, 13: 33,
    14: 8, 15: 10, 16: 36, 17: 11, 18: 12, 19: 35, 20: 38, 21: 40, 22: 15, 23: 16,
    24: 18, 25: 22, 26: 37, 27: 13,
}


def pitch_command(vangle):
    """Vertical error (radians, + = target below image center) -> motor effort (-100..100, + = up)."""
    magnitude = cfg.PITCH_GAIN * abs(vangle)
    magnitude = max(cfg.PITCH_MIN_SPEED, min(cfg.PITCH_MAX_SPEED, magnitude))
    return -magnitude if vangle > 0 else magnitude      # target below center -> tilt down


class Pitch:
    def __init__(self):
        # Read config first, so a bad or outdated config fails BEFORE any GPIO pin is touched
        self.position = cfg.PITCH_START_POSITION * cfg.PITCH_TRAVEL_BUDGET
        self.cmd = 0.0          # current motor command, -100..100 (+ = up)
        self.requested = 0.0    # what track() last asked for (for printing)
        self.last_t = time.time()

        if GPIO.getmode() is None:
            GPIO.setmode(GPIO.BCM)
        board_mode = GPIO.getmode() == GPIO.BOARD
        pin = lambda bcm: BCM_TO_BOARD[bcm] if board_mode else bcm

        self.in1, self.in2, self.en = pin(cfg.PITCH_IN1), pin(cfg.PITCH_IN2), pin(cfg.PITCH_EN)
        self.limit_down = pin(cfg.PITCH_LIMIT_DOWN)
        self.motor_pins = [self.in1, self.in2, self.en]
        self.switch_pins = [self.limit_down] if cfg.USE_BOTTOM_SWITCH else []

        GPIO.setup(self.motor_pins, GPIO.OUT, initial=GPIO.LOW)     # motor starts off
        if self.switch_pins:
            GPIO.setup(self.switch_pins, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        self.pwm = GPIO.PWM(self.en, cfg.PITCH_PWM_FREQ)
        self.pwm.start(0)

    # ------------------------------------------------------------------
    # Public methods
    # ------------------------------------------------------------------
    def drive(self, speed):
        """speed: -100 (down) to +100 (up). Returns True if moving, False if stopped or blocked."""
        self.service()
        if speed == 0 or (speed < 0 and self.at_bottom()):
            self._motor(0)
            return False
        self._motor(speed)
        return True

    def track(self, vangle):
        """THE pitch-tracking step, shared by the test script and the search script.
        Call once per frame while the target is visible. vangle = vertical error in radians
        (+ = target below center). Returns:
            "centered" - within PITCH_MARGIN, motor stopped
            "moving"   - motor is tilting toward the target
            "limit"    - target still off-center but the barrel can't tilt down any further"""
        if abs(vangle) < cfg.PITCH_MARGIN:
            self.requested = 0.0
            self.stop()
            return "centered"
        self.requested = pitch_command(vangle)
        return "moving" if self.drive(self.requested) else "limit"

    def stop(self):
        self.service()
        self._motor(0)

    def describe(self):
        """One-line summary of how the pitch motor was set up (for startup diagnostics)."""
        mode = "BOARD" if GPIO.getmode() == GPIO.BOARD else "BCM"
        return ("GPIO mode %s | IN1=%d IN2=%d EN=%d | start position %.2f of %.2f s | direction %+d"
                % (mode, self.in1, self.in2, self.en, self.position, cfg.PITCH_TRAVEL_BUDGET,
                   cfg.PITCH_DIRECTION))

    def at_bottom(self):
        """True if the barrel can't tilt down any further (travel budget used up or bottom switch)."""
        return self.position >= cfg.PITCH_TRAVEL_BUDGET or self._bottom_pressed()

    def service(self):
        """Call every loop. Updates the position estimate and stops the motor at the limits."""
        now = time.time()
        dt, self.last_t = now - self.last_t, now

        self.position -= self.cmd / cfg.PITCH_REF_SPEED * dt    # moving up reduces position
        if self._bottom_pressed():                              # the switch re-syncs the estimate
            self.position = cfg.PITCH_TRAVEL_BUDGET
        self.position = max(0.0, min(cfg.PITCH_TRAVEL_BUDGET, self.position))   # 0 = top: re-zero only

        if self.cmd < 0 and self.position >= cfg.PITCH_TRAVEL_BUDGET:
            self._motor(0)      # stop at the bottom; there is no upward limit

    def cleanup(self):
        self._motor(0)
        self.pwm.stop()
        GPIO.cleanup(self.motor_pins + self.switch_pins)    # leaves the wheel pins alone

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------
    def _bottom_pressed(self):
        if not cfg.USE_BOTTOM_SWITCH:
            return False
        level = GPIO.input(self.limit_down)
        return level == (GPIO.HIGH if cfg.BOTTOM_SWITCH_NC else GPIO.LOW)

    def _motor(self, speed):
        """Set the L298N outputs directly, with no safety checks. 0 = stop (brake or coast)."""
        self.cmd = max(-100, min(100, speed))
        if speed == 0:
            brake = cfg.PITCH_BRAKE
            GPIO.output(self.in1, brake)
            GPIO.output(self.in2, brake)
            self.pwm.ChangeDutyCycle(100 if brake else 0)
        else:
            up = (speed > 0) == (cfg.PITCH_DIRECTION == 1)
            GPIO.output(self.in1, up)
            GPIO.output(self.in2, not up)
            self.pwm.ChangeDutyCycle(abs(self.cmd))


def _run_for(pitch, speed, seconds):
    end = time.time() + seconds
    while time.time() < end:
        pitch.drive(speed)
        time.sleep(0.02)
    pitch.stop()


if __name__ == "__main__":
    # Movement test: down for a short time, then back up the same amount.
    # Place the barrel at the position set by PITCH_START_POSITION first.
    p = Pitch()
    try:
        t = 0.4 * cfg.PITCH_TRAVEL_BUDGET
        print("Moving down...")
        _run_for(p, -cfg.PITCH_REF_SPEED, t)
        print("Estimated position: %.2f of %.2f" % (p.position, cfg.PITCH_TRAVEL_BUDGET))
        time.sleep(0.5)
        print("Moving back up...")
        _run_for(p, cfg.PITCH_REF_SPEED, t)
        print("Estimated position: %.2f of %.2f" % (p.position, cfg.PITCH_TRAVEL_BUDGET))
    except KeyboardInterrupt:
        pass
    finally:
        p.cleanup()