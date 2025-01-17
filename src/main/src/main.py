#!/usr/bin/env python

# Imports
import threading
import asyncio
import rospy
import json
import websockets
import base64
import smbus
import cv2
import time
import numpy as np
# LoRa
import meshtastic
import meshtastic.serial_interface


import odrive
import sys
from odrive.enums import *
from odrive.utils import dump_errors
from typing import Dict, Tuple, Any, Union
from fibre.libfibre import ObjectLostError

from cv_bridge import CvBridge, CvBridgeError
from aiortc import (
    RTCIceCandidate,
    RTCPeerConnection,
    RTCSessionDescription,
    VideoStreamTrack,
	RTCConfiguration, RTCIceServer
)
from aiortc.contrib.signaling import object_from_string, object_to_string
from aiortc.contrib.media import MediaRelay
from av import VideoFrame

from sensor_msgs.msg import NavSatFix, Image
from pubsub import pub

# Define constants
CAMERA_TOPIC = "/usb_cam/image_raw"
GPS_TOPIC = "/fix"
WEBSOCKET_ADDR = "ws://localhost:8000/"
BUS_ADDRESS = 0x08


class Odrive_Arm:
    """
    Wrapper for the two odrive controllers.
    """

    def __init__(self, serial_X: str, serial_YZ: str):
        self.serial_X = serial_X
        self.serial_YZ = serial_YZ
        self.axes = {}  # Initialize axes dictionary
        self._connect_to_odrive()
        self._configure_for_velocity()

    def _configure_for_velocity(self):
        for axis in self.axes.values():
            axis.controller.config.vel_ramp_rate = 3
            axis.controller.config.input_mode = INPUT_MODE_VEL_RAMP
            self.odrv_Y.save_configuration()
            self.odrv_X.save_configuration()

    def _connect_to_odrive(self):
        print("finding YZ odrive...")
        self.odrv_Y = odrive.find_any(serial_number=self.serial_YZ)
        assert self.odrv_Y is not None and not isinstance(self.odrv_Y, list)

        print("finding X odrive...")
        self.odrv_X = odrive.find_any(serial_number=self.serial_X)
        assert self.odrv_X is not None and not isinstance(self.odrv_X, list)

        self.axes = {
            "X": self.odrv_X.axis0,
            "A": self.odrv_X.axis1,
            "Y": self.odrv_Y.axis1,
            "Z": self.odrv_Y.axis0,
        }
        print("ODrives are connected, dumping previous errors")
        print("YZ Odrive Errors:")
        dump_errors(self.odrv_Y, True)
        print("X Odrive Errors:")
        dump_errors(self.odrv_X, True)
        print("\nOdrive errors are here\n")
        for axis_id in self.axes:
            self._set_state(axis_id, AXIS_STATE_CLOSED_LOOP_CONTROL)

    def _check_connected(RTCPeerConnectionself):
        assert self.odrv_X is not None and not isinstance(self.odrv_X, list)
        assert self.odrv_Y is not None and not isinstance(self.odrv_Y, list)
        assert self.axes is not None

    def move_axis(self, axis_id: str, velocity: float):
        assert axis_id in self.axes
        print(f"axis[{axis_id}]")
        try:
            self.axes[axis_id].controller.input_vel = velocity
        except AttributeError:
            pass

    def move(self, vel: Tuple[float, float, float, float]):
        for axis_id, velocity in zip(self.axes.keys(), vel):
            self.move_axis(axis_id, velocity)

    def _set_state(self, axis_id: str, state):
        assert axis_id in self.axes
        axis = self.axes[axis_id]
        print(axis_id)
        axis.requested_state = state

    def _hold(self):
        for axis_id in self.axes:
            self._set_state(axis_id, AXIS_STATE_IDLE)




# Core class
class Core:
	WSconnected = False
	WS_url = WEBSOCKET_ADDR
	

	# Initiating core
	def __init__(self):
		rospy.init_node("core", anonymous=True)
		rospy.loginfo("ROS node initialized.")
		# Odrive interface
		#self.arm = Odrive_Arm("207039925453", "207C398D5453")
		
		self.ws = None
		
		self.bridge = CvBridge()
		self.relay = MediaRelay()
		
		# LoRa interface
		#self.interface = meshtastic.serial_interface.SerialInterface(devPath="/dev/ttyUSB0")
		self.init_subscribers()
		#rospy.spin()
		
	
		  
        # LoRa callbacks
	def on_lora_connect(self, interface, topic=pub.AUTO_TOPIC):
		self.interface.sendText("Connection established!")
		print("Connection established!")


	def on_lora_lost(self, interface, topic=pub.AUTO_TOPIC):
		self.interface.sendText("Connection lost!")
		print("Connection lost!")
		self.odrive_control(0, 0)


	def on_lora_receive(self, packet, interface):
		data = packet["decoded"]["text"]
		print(f"Packet received: ", data)
		if "control" in data:
			self.handle_control(data)


	# Initiating subscribers
	def init_subscribjsoners(self):
		rospy.Subscriber(CAMERA_TOPIC, Image, self.camera_callback)
		rospy.Subscriber(GPS_TOPIC, NavSatFix, self.gps_callback)
		rospy.spin()
		#LoRa subscribers
		#pub.subscribe(self.on_lora_connect, "meshtastic.connection.established")
		#pub.subscribe(self.on_lora_lost, "meshtastic.connection.lost")
		#pub.subscribe(self.on_lora_receive, "meshtastic.receive.text")

	# Camera callback
	def camera_callback(self, msg):
		bridge = CvBridge()
		rospy.loginfo("Received an image message")
		self.frame = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
		self.video_track.set_frame(self.frame)

	

	# GPS callback
	def gps_callback(self, data):
		gps_data = {"latitude": data.latitude, "longitude": data.longitude}
		gps_msg = {"action": "send", "message": json.dumps(gps_data)}
		# self.interface.sendText(gps_msg)
		
	

	def on_error(self, error):
		rospy.logerr("[Core] websocket error", error)

	# I2C connection to Arduino
	def i2c_write(self, value):
		byte_value = [ord(c) for c in value]
		print("start")
		smbus.SMBus(8).write_i2c_block_data(
			BUS_ADDRESS, 0x00, byte_value
		)
		print("end")
		return -1
		
	# ODrive Motor control
	def odrive_control(self, x, y):
		left_speed = 500 * y
		right_speed = 500 * y
		if x != 0:
			left_speed += 500 * x
			right_speed -= 500 * x
		#self.arm.move((-right_speed, -right_speed, left_speed, left_speed))

	# Handling controls from the Console
	def handle_control(self, cmd):
		cmd = json.loads(cmd)
		control_data = cmd.get('control', {})
		# x = int(control_data.get("x", 0) * 100)
		# y = int(control_data.get("y", 0) * 100)
		x = int(control_data.get("x", 0))
		y = int(control_data.get("y", 0))
		print(x, y)
		self.odrive_control(x, y)
		# arg = "{},{}".format(x, y)
		# self.i2c_write(arg)

# Main
if __name__ == "__main__":
	core = Core()

	# Run the asyncio event loop in a separate thread
	loop = asyncio.new_event_loop()
	asyncio.set_event_loop(loop)
	loop_thread = threading.Thread(
		target=loop.run_until_complete, args=(core.init_websocket(),)
	)
	loop_thread.start()
	# rospy.spin()
	loop.stop()
