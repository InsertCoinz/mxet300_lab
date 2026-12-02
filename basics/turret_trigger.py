# turret_trigger.py
# Trigger servo: a pinion gear on the servo drives a straight rack that pushes the trigger.
# Wiring: yellow (signal) -> pin 33 (GPIO 13), brown (ground) -> pin 34, red (+5V) -> 5V supply.
#
# fire() = move the rack from TRIGGER_REST_ANGLE to TRIGGER_FIRE_ANGLE, hold, then pull it back.
# All settings are in target_config.py (TRIGGER_...).
#
# FINDING THE ANGLES (do this first, before using fire()):
#   python3 turret_trigger.py
#   Type an angle (e.g. 90) and press Enter to move there. Creep toward each end in small
#   steps (5 degrees). If the servo buzzes, strains, or the rack hits the end, back off
#   right away. A rack at the end of travel stalls the servo, which draws a lot of current.
#   Write down the angle where the rack is fully back (REST) and where it just pulls the
#   trigger (FIRE), then put both in target_config.py. Type "f" to test a full shot.

import time
import RPi.GPIO as GPIO
import target_config as cfg
from turret_pitch import BCM_TO_BOARD

SERVO_FREQ = 50     # Hz: standard hobby servo signal (one pulse every 20 ms)


class Trigger:
    def __init__(self):
        if GPIO.getmode() is None:
            GPIO.setmode(GPIO.BCM)
        board_mode = GPIO.getmode() == GPIO.BOARD
        self.pin = BCM_TO_BOARD[cfg.TRIGGER_PIN] if board_mode else cfg.TRIGGER_PIN

        GPIO.setup(self.pin, GPIO.OUT, initial=GPIO.LOW)
        self.pwm = GPIO.PWM(self.pin, SERVO_FREQ)
        self.pwm.start(0)
        self.angle = None
        self.move_to(cfg.TRIGGER_REST_ANGLE)        # start with the rack pulled back
        self.relax()

    def move_to(self, angle, wait=None):
        """Move the servo to an angle (0-180) and wait for it to get there."""
        angle = max(0.0, min(180.0, float(angle)))
        pulse_ms = cfg.TRIGGER_MIN_PULSE_MS + (cfg.TRIGGER_MAX_PULSE_MS - cfg.TRIGGER_MIN_PULSE_MS) * angle / 180.0
        self.pwm.ChangeDutyCycle(pulse_ms / (1000.0 / SERVO_FREQ) * 100.0)   # pulse width -> duty %
        self.angle = angle
        time.sleep(cfg.TRIGGER_MOVE_TIME if wait is None else wait)

    def relax(self):
        """Stop sending pulses. The servo stops holding (and stops buzzing or getting warm)."""
        if cfg.TRIGGER_RELAX:
            self.pwm.ChangeDutyCycle(0)

    def fire(self, shots=1):
        """Push the rack to pull the trigger, hold, then pull it back. Blocks for about
        shots x (2 x TRIGGER_MOVE_TIME + TRIGGER_HOLD_TIME) seconds."""
        for i in range(shots):
            self.move_to(cfg.TRIGGER_FIRE_ANGLE)
            time.sleep(cfg.TRIGGER_HOLD_TIME)
            self.move_to(cfg.TRIGGER_REST_ANGLE)
            if i < shots - 1:
                time.sleep(cfg.TRIGGER_BETWEEN_SHOTS)
        self.relax()

    def cleanup(self):
        try:
            self.move_to(cfg.TRIGGER_REST_ANGLE)    # leave the rack pulled back
        finally:
            self.pwm.stop()
            GPIO.cleanup(self.pin)                  # leaves the wheel and pitch pins alone


if __name__ == "__main__":
    t = Trigger()
    print("Trigger servo on GPIO %d (pin 33). Rack moved to REST = %.0f deg."
          % (cfg.TRIGGER_PIN, cfg.TRIGGER_REST_ANGLE))
    print("Type an angle 0-180 to move there, 'f' to fire once, 'r' for rest, 'q' to quit.")
    try:
        while True:
            cmd = input("> ").strip().lower()
            if cmd in ("q", "quit", "exit"):
                break
            elif cmd == "f":
                print("Firing: %.0f -> %.0f -> %.0f"
                      % (cfg.TRIGGER_REST_ANGLE, cfg.TRIGGER_FIRE_ANGLE, cfg.TRIGGER_REST_ANGLE))
                for i in range(0,14):
                    t.fire()
                    t.relax()
                    i+=1
            elif cmd == "r":
                t.move_to(cfg.TRIGGER_REST_ANGLE)
                t.relax()
            else:
                try:
                    t.move_to(float(cmd))
                    print("At %.0f deg" % t.angle)
                    t.relax()
                except ValueError:
                    print("Type a number, 'f', 'r', or 'q'.")
    except KeyboardInterrupt:
        pass
    finally:
        t.cleanup()
        print("Exiting trigger test.")