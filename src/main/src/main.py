#!/usr/bin/env python

# Imports
import rospy
import json
import websocket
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


from sensor_msgs.msg import NavSatFix, Image
from cv_bridge import CvBridge
from pubsub import pub

# Define constants
CAMERA_TOPIC = "/usb_cam/image_raw"
GPS_TOPIC = "/fix"
WEBSOCKET_ADDR = "wss://mrbwjuh5n3.execute-api.eu-north-1.amazonaws.com/prod"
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

    def _check_connected(self):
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
	ws = None

	# Initiating core
	def __init__(self):
		rospy.init_node("core", anonymous=True)
		# Odrive interface
		self.arm = Odrive_Arm("207039925453", "207C398D5453")
		
		#self.websocket()
		
		# LoRa interface
		self.interface = meshtastic.serial_interface.SerialInterface(devPath="/dev/ttyUSB0")
		self.init_subscribers()
		rospy.spin()
		
		  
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
	def init_subscribers(self):
		rospy.Subscriber(CAMERA_TOPIC, Image, self.camera_callback)
		rospy.Subscriber(GPS_TOPIC, NavSatFix, self.gps_callback)
		#LoRa subscribers
		pub.subscribe(self.on_lora_connect, "meshtastic.connection.established")
		pub.subscribe(self.on_lora_lost, "meshtastic.connection.lost")
		pub.subscribe(self.on_lora_receive, "meshtastic.receive.text")

	# Camera callback
	def camera_callback(self, data):
		try:
			cv_image = CvBridge().imgmsg_to_cv2(data, "bgr8")
		except CvBridgeError as e:
			rospy.logerr(e)
			return

	# GPS callback
	def gps_callback(self, data):
		gps_data = {"latitude": data.latitude, "longitude": data.longitude}
		gps_msg = {"action": "send", "message": json.dumps(gps_data)}
		# self.interface.sendText(gps_msg)

	# WebSocket connection
	def websocket(self):
		if not Core.WSconnected:
			WS_url = Core.WS_url
			Core.ws = websocket.WebSocketApp(
				WS_url,
				on_message=self.on_message,
				on_error=self.on_error,
				on_close=self.on_close,
			)
			Core.ws.on_open = self.on_open
			Core.ws.run_forever(ping_interval=13, ping_timeout=10)

	# WebSocket callbacks
	def on_open(self, ws):
		Core.WSconnected = True
		msg = {
			"action": "send",
			"message": "Connected to WebSocket",
		}
		Core.ws.send(json.dumps(msg))
		rospy.loginfo("[Core] connected to websocket")

	def on_close(self, ws):
		Core.WSconnected = False
		self.websocket()

	def on_message(self, ws, message):
		self.handle_control(message)

	def on_error(self, ws, error):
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
    		self.arm.move((-right_speed, -right_speed, left_speed, left_speed))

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
	start = Core()
	rospy.loginfo("The core has been successfully started!")
