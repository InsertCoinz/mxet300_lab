import time
import L2_compass_heading as comp
import L1_log as log

def get_heading():
    return comp.get_heading()

def get_direction():
    heading = get_heading();
    if heading >= -22.5 and heading <= 22.5:
        return "N"
    elif heading > 22.5 and heading < 67.5:
        return "NE"
    elif heading >= 67.5 and heading <= 112.5:
        return "E"
    elif heading > 112.5 and heading < 157.5:
        return "SE"
    elif heading >= 157.5 or heading <= -157.5:
        return "S"
    elif heading > -157.5 and heading < -112.5:
        return "SW"
    elif heading >= -112.5 and heading <= -67.5:
        return "W"
    elif heading > -67.5 and heading < -22.5:
        return "NW"


while(1):
    log.tmpFile(get_heading(), "heading.txt")
    log.stringTmpFile(get_direction(), "direction.txt")
    time.sleep(1)
