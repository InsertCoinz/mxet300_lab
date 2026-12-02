# servo_check.py
# Bare-minimum servo test: no config file, no other robot code.
# Sends a steady signal on GPIO 13 (pin 33) and moves the servo 45 -> 90 -> 135 -> 90 degrees,
# holding each spot for 2 seconds, so even a slow or weak servo has time to move.
#
# Run:  python3 servo_check.py
# Watch the servo gear. Keep fingers clear and the rack in a spot where it can move a bit.

import time
import RPi.GPIO as GPIO

PIN = 13            # BCM number for physical pin 33
FREQ = 50           # standard servo signal: one pulse every 20 ms

def duty_for(angle):
    pulse_ms = 0.5 + 2.0 * angle / 180.0        # 0.5 ms = 0 deg ... 2.5 ms = 180 deg
    return pulse_ms / 20.0 * 100.0

GPIO.setmode(GPIO.BCM)
GPIO.setup(PIN, GPIO.OUT, initial=GPIO.LOW)
pwm = GPIO.PWM(PIN, FREQ)
pwm.start(0)

try:
    for angle in (45, 90, 135, 90):
        print("Moving to %3d deg (duty %.2f%%)..." % (angle, duty_for(angle)))
        pwm.ChangeDutyCycle(duty_for(angle))
        time.sleep(2.0)
    print("Done. Did the gear turn one way, back, the other way, and back?")
except KeyboardInterrupt:
    pass
finally:
    pwm.stop()
    GPIO.cleanup(PIN)