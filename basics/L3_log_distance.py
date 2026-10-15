import L1_log as log
import L1_lidar as lidar
import L2_vector as vec
from time import sleep
from numpy import cos, sin, deg2rad
sensor = lidar.Lidar()
sensor.connect()
sensor.run()
sleep(2) # let the first scan arrive
while True:
    nearest = vec.getNearest(sensor.get())
    log.tmpFile(nearest[0],"distance.txt")
    log.tmpFile(nearest[1],"angle.txt")
    log.tmpFile(nearest[0]*cos(deg2rad(nearest[1])),"x.txt")
    log.tmpFile(nearest[0]*sin(deg2rad(nearest[1])),"y.txt")
    sleep(0.2)