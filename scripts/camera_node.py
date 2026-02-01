#!/usr/bin/env python3
import rospy
import numpy as np
import os
import subprocess
import time
from sensor_msgs.msg import Image

WIDTH, HEIGHT = 640, 480
PIPE_PATH = "/tmp/camera_pipe"

def run_camera():
    rospy.init_node('camera_node')
    pub = rospy.Publisher("/camera/raw", Image, queue_size=1)

    # 1. Clean up old pipe
    if os.path.exists(PIPE_PATH):
        os.remove(PIPE_PATH)
    os.mkfifo(PIPE_PATH)

    # 2. GStreamer Command
    # Added 'videoconvert' and 'appsink' style logic for stability
    gst_cmd = (
        "gst-launch-1.0 nvarguscamerasrc ! "
        "'video/x-raw(memory:NVMM),width=1280,height=720,framerate=60/1' ! "
        "nvvidconv flip-method=2 ! video/x-raw,width=640,height=480,format=BGRx ! "
        "videoconvert ! video/x-raw,format=BGR ! filesink location={}"
    ).format(PIPE_PATH)

    rospy.loginfo("Starting GStreamer...")
    process = subprocess.Popen(gst_cmd, shell=True)
    
    # Wait a second for the pipe to populate
    time.sleep(2)

    try:
        # Open in non-blocking mode first to check if it exists
        fifo = os.open(PIPE_PATH, os.O_RDONLY)
        rospy.loginfo("✅ Camera Pipe Opened!")

        while not rospy.is_shutdown():
            # Read exactly 1 frame
            raw_data = os.read(fifo, WIDTH * HEIGHT * 3)
            
            if not raw_data or len(raw_data) < (WIDTH * HEIGHT * 3):
                continue
            
            # Create ROS Message
            msg = Image()
            msg.header.stamp = rospy.Time.now()
            msg.height, msg.width = HEIGHT, WIDTH
            msg.encoding = "bgr8"
            msg.step = WIDTH * 3
            msg.data = raw_data
            pub.publish(msg)

    except Exception as e:
        rospy.logerr("Pipe Error: {}".format(e))
    finally:
        process.terminate()
        os.close(fifo)
        if os.path.exists(PIPE_PATH):
            os.remove(PIPE_PATH)

if __name__ == "__main__":
    run_camera()
