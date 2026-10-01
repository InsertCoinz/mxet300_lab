import time
import L2_kinematics as kine
import L1_log as log

while 1:
    speeds = kine.getMotion()
    log.tmpFile(speeds[0], "forwardSpeed.txt")
    log.tmpFile(speeds[1], "turnSpeed.txt")
    log.tmpFile(kine.pdCurrents[0], "leftWheelSpeed.txt")
    log.tmpFile(kine.pdCurrents[1], "rightWheelSpeed.txt")
    print("forwardSpeed: ", speeds[0], "\tturnSpeed: ", speeds[1], "\tleftWheelSpeed: ", kine.pdCurrents[0], "\trightWheelSpeed: ", kine.pdCurrents[1])
    time.sleep(0.2)                         # wait 100ms before next measurement