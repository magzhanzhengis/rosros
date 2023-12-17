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

from sensor_msgs.msg import NavSatFix, Image
from cv_bridge import CvBridge

# Define constants
CAMERA_TOPIC = "/usb_cam/image_raw"
GPS_TOPIC = "/fix"
WEBSOCKET_ADDR = "wss://mrbwjuh5n3.execute-api.eu-north-1.amazonaws.com/prod"
BUS_ADDRESS = 0x08

# Core class
class Core:
	WSconnected = False
	WS_url = WEBSOCKET_ADDR
	ws = None

	# Initiating core
	def __init__(self):
		rospy.init_node("core", anonymous=True)
		self.init_subscribers()
		self.websocket()
		rospy.spin()

	# Initiating subscribers
	def init_subscribers(self):
		rospy.Subscriber(CAMERA_TOPIC, Image, self.camera_callback)
		rospy.Subscriber(GPS_TOPIC, NavSatFix, self.gps_callback)

	# Camera callback
	def camera_callback(self, data):
		try:
			cv_image = CvBridge().imgmsg_to_cv2(data, "bgr8")
		except CvBridgeError as e:
			rospy.logerr(e)
			return

	# GPS callback
	def gps_callback(self, data):
		gps_data = {
			"gps": {
				"latitude": data.latitude,
				"longitude": data.longitude,
			}
		}
		if Core.WSconnected:
			gps_msg = {
				"action": "send",
				"message": json.dumps(gps_data),
			}
		Core.ws.send(json.dumps(gps_msg))
		time.sleep(5)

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
		smbus.SMBus(1).write_i2c_block_data(
			BUS_ADDRESS, 0x00, byte_value
		)
		print("end")
		return -1

	# Handling controls from the Console
	def handle_control(self, cmd):
		cmd = json.loads(cmd)
		control_data = cmd.get('control', {})
		x = int(control_data.get("x", 0) * 100)
		y = int(control_data.get("y", 0) * 100)
		print(x, y)
		arg = "{},{}".format(x, y)
		self.i2c_write(arg)

# Main
if __name__ == "__main__":
	start = Core()
	rospy.loginfo("The core has been successfully started!")
