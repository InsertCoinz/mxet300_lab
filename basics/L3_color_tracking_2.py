# L3_color_tracking.py
# This program was designed to have SCUTTLE following a target using a USB camera input

import cv2              # For image capture and processing
import numpy as np      
import L2_speed_control as sc
import L2_inverse_kinematics as ik
import L2_kinematics as kin
import netifaces as ni
from time import sleep
from math import radians, pi

# Gets IP to grab MJPG stream
def getIp():
    for interface in ni.interfaces()[1:]:   #For interfaces eth0 and wlan0
    
        try:
            ip = ni.ifaddresses(interface)[ni.AF_INET][0]['addr']
            return ip
            
        except KeyError:                    #We get a KeyError if the interface does not have the info
            continue                        #Try the next interface since this one has no IPv4
        
    return 0
    
#    Camera
stream_ip = getIp()
if not stream_ip: 
    print("Failed to get IP for camera stream")
    exit()

camera_input = 'http://' + stream_ip + ':8090/?action=stream'   # Address for stream

size_w  = 240   # Resized image width. This is the image width in pixels.
size_h = 160	# Resized image height. This is the image height in pixels.

fov = 1         # Camera field of view in rad (estimate)

#    Color Range, described in HSV
red = [0, 75, 225, 185, 220, 255]
green = [40, 100, 80, 115, 185, 200]
yellow = [10, 200, 80, 60, 255, 255]
target_width = 50      # Target pixel width of tracked object
target_height = 50
angle_margin = 0.1      # Radians object can be from image center to be considered "centered"
width_margin = 10       # Minimum width error to drive forward/back

def trackColor(image, color):
    height, width, channels = image.shape                       # Get shape of image
    v1_min = color[0];
    v2_min = color[1];
    v3_min = color[2];
    v1_max = color[3];
    v2_max = color[4];
    v3_max = color[5];
    thresh = cv2.inRange(image, (v1_min, v2_min, v3_min), (v1_max, v2_max, v3_max))   # Find all pixels in color range

    kernel = np.ones((5,5),np.uint8)                            # Set kernel size
    mask = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)     # Open morph: removes noise w/ erode followed by dilate
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)      # Close morph: fills openings w/ dilate followed by erode
    cnts = cv2.findContours(mask.copy(), cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE)[-2]                        # Find closed shapes in image
    
    if len(cnts) and len(cnts) < 3:                             # If more than 0 and less than 3 closed shapes exist

        c = max(cnts, key=cv2.contourArea)                      # return the largest target area
        x,y,w,h = cv2.boundingRect(c)                           # Get bounding rectangle (x,y,w,h) of the largest contour
        center = (int(x+0.5*w), int(y+0.5*h))                   # defines center of rectangle around the largest target area
        angle = round(((center[0]/width)-0.5)*fov, 3)           # angle of vector towards target center from camera, where 0 deg is centered
        anglev = round(((center[1]/height)-0.5)*fov, 3)
    else:
        w = 0
        h = 0
        angle = 0
    return [angle, w, h]


def main():
    
    # Try opening camera with default method
    try:
        camera = cv2.VideoCapture(0)    
    except: pass

    # Try opening camera stream if default method failed
    if not camera.isOpened():
        camera = cv2.VideoCapture(camera_input)    

    camera.set(3, size_w)                       # Set width of images that will be retrived from camera
    camera.set(4, size_h)                       # Set height of images that will be retrived from camera

    try:
        while True:
            sleep(.05)                                          

            ret, image = camera.read()  # Get image from camera

            # Make sure image was grabbed
            if not ret:
                print("Failed to retrieve image!")
                break

            image = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)              # Convert image to HSV

            angle_r, w_r, anglev_r, h_r = trackColor(image, red)
            angle_g, w_g, anglev_g, h_g = trackColor(image, green)
            angle_y, w_y, anglev_y, h_y = trackColor(image, yellow)

            #if(h_r):
            #   if anglev_r > angle_margin:
            #       move the turret down
            #   else if anglev_r < -1 * angle_margin:
            #       move the turret up
            #   else:
            #       stop the turret



            if(w_r):
                wheel_measured = kin.getPdCurrent()                     # Wheel speed measurements

                # If robot is facing target
                if abs(angle_r) < angle_margin:                                 
                    e_width = target_width - w_r                          # Find error in target width and measured width

                    # If error width is within acceptable margin
                    if abs(e_width) < width_margin:
                        sc.driveOpenLoop(np.array([0.,0.]))             # Stop when centered and aligned
                        print("Aligned! ",w_r)
                        continue

                    fwd_effort = e_width/target_width                   
                    
                    wheel_speed = ik.getPdTargets(np.array([0.8*fwd_effort, -0.5*angle_r]))   # Find wheel speeds for approach and heading correction
                    sc.driveClosedLoop(wheel_speed, wheel_measured, 0)  # Drive closed loop
                    print("Angle: ", angle_r, " | Target L/R: ", *wheel_speed, " | Measured L\R: ", *wheel_measured)

                    wheel_speed = ik.getPdTargets(np.array([0, -1.1*angle_r]))    # Find wheel speeds for only turning

                    sc.driveClosedLoop(wheel_speed, wheel_measured, 0)          # Drive robot
                    print("Angle: ", angle_r, " | Target L/R: ", *wheel_speed, " | Measured L\R: ", *wheel_measured)

            else:
                print("Red not visible")
                sc.driveOpenLoop(np.array([0.,0.]))         # stop if no targets detected

            if(w_g):
                print("Green visible: ", w_g, angle_g)

            if(w_y):
                print("Yellow visible: ", w_y, angle_y)

    except KeyboardInterrupt: # condition added to catch a "Ctrl-C" event and exit cleanly
        pass

    finally:
    	print("Exiting Color Tracking.")

if __name__ == '__main__':
    main()
