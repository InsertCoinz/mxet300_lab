import time
import L1_ina as ina
import L1_log as log

while(1):
    log.tmpFile(ina.readVolts(), "voltage.txt")
    time.sleep(1)