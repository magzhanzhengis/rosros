#!/usr/bin/env python

import threading
import asyncio
import json
import cv2
import smbus
import base64
import time
import numpy as np
import rospy
import meshtastic
import meshtastic.serial_interface

from sensor_msgs.msg import Image, NavSatFix
from cv_bridge import CvBridge, CvBridgeError
from pubsub import pub

# Define constants
CAMERA_TOPIC = "/usb_cam/image_raw"
GPS_TOPIC = "/fix"
BUS_ADDRESS = 0x08

# LoRa callbacks
def onConnection(interface, topic=pub.AUTO_TOPIC):
    interface.sendText("Connection established!")
    print("Connection established!")
    
def onLost(interface, topic=pub.AUTO_TOPIC):
    interface.sendText("Connection lost!")
    print("Connection lost!")
    i2c_write(0,0)

def onReceive(packet, interface):
    data = packet['decoded']['text']
    print(f"Packet received: ", data)
    if 'control' in data:
        handle_control(data)

# Initialize ROS subscribers
def init_subscribers():
    rospy.Subscriber(CAMERA_TOPIC, Image, camera_callback)
    rospy.Subscriber(GPS_TOPIC, NavSatFix, gps_callback)
    # LoRa subscribers
    pub.subscribe(onConnection, "meshtastic.connection.established")
    pub.subscribe(onLost, "meshtastic.connection.lost")
    pub.subscribe(onReceive, "meshtastic.receive.text")

# Camera callback
def camera_callback(data):
    try:
        cv_image = CvBridge().imgmsg_to_cv2(data, 'bgr8')
    except CvBridgeError as e:
        rospy.logerr(e)
        return
        
# GPS callback
def gps_callback(data):
    gps_data = {"latitude": data.latitude, "longitude": data.longitude}
    gps_msg = {"action": "send", "message": json.dumps(gps_data)}
    interface.sendText(gps_msg)
    
# I2C connection to Arduino
def i2c_write(value):
    byte_value = [ord(c) for c in value]
    print("start")
    smbus.SMBus(8).write_i2c_block_data(BUS_ADDRESS, 0x00, byte_value)
    print("end")
    return -1

# Handling controls from the Console 
def handle_control(cmd):
    cmd = json.loads(cmd)
    print(f'cmd: ', cmd)
    control_data = cmd.get("control", {}) 
    print(f'control_data: ', control_data)
    x = int(control_data.get("x", 0) * 100)
    y = int(control_data.get("y", 0) * 100)
    print(f'x, y: ', x, y)
    arg = "{},{}".format(x, y)
    print(f'arg: ', arg)
    i2c_write(arg)

# Main
if __name__ == "__main__":
    rospy.init_node("core", anonymous=True)
    rospy.loginfo("ROS node initialized.")
    # LoRa interface
    interface = meshtastic.serial_interface.SerialInterface()
    init_subscribers()
    rospy.spin()
