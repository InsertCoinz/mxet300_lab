import RPi.GPIO as GPIO
from time import sleep

IN1, IN2, ENA = 25, 5, 12   # BCM (GPIO) numbers
SPEED = 100                  # percent duty cycle
RUN_TIME = 0.7            # seconds

GPIO.setmode(GPIO.BCM)
GPIO.setup([IN1, IN2, ENA], GPIO.OUT)
pwm = GPIO.PWM(ENA, 1000)   # 1 kHz
pwm.start(0)

def run(forward):
    GPIO.output(IN1, forward)
    GPIO.output(IN2, not forward)
    pwm.ChangeDutyCycle(SPEED)

def stop():
    pwm.ChangeDutyCycle(0)
    GPIO.output(IN1, 0)
    GPIO.output(IN2, 0)

try:
  
    #print("Direction 2 (back)...")
    #run(False)
    #sleep(RUN_TIME)
    #stop()
    #print("Done.")

    print("Direction 1...")
    run(True)
    sleep(RUN_TIME)
    stop()
    sleep(0.5)
    
except KeyboardInterrupt:
    pass

finally:
    stop()
    pwm.stop()
    GPIO.cleanup([IN1, IN2, ENA])