#!/usr/bin/env python

import rospy
import json
import websocket
import base64
import smbus
import cv2
import time
import numpy as np

import gi
gi.require_version('Gst', '1.0')
gi.require_version('GstVideo', '1.0')
gi.require_version('GstRtspServer', '1.0')
from gi.repository import GObject, Gst, GstVideo, GstRtspServer

from sensor_msgs.msg import Imu, NavSatFix
from cv_bridge import CvBridge

# Define constants
IMU_TOPIC = "/imu/data"
GPS_TOPIC = "/fix"
WEBSOCKET_ADDR = "wss://mrbwjuh5n3.execute-api.eu-north-1.amazonaws.com/prod"
BUS_ADDRESS = 0x08

class Core:
    WSconnected = False
    WS_url = WEBSOCKET_ADDR
    ws = None

    def __init__(self):
        rospy.init_node("core", anonymous=True)
        self.init_subscribers()
	self.websocket()
	self.rtsp_stream()
        rospy.spin()

    # RTSP Stream
    def rtsp_stream(self):
	Gst.init(None)
	mainloop = GObject.MainLoop()
	server = GstRtspServer.RTSPServer()
	mounts = server.get_mount_points()
	factory = GstRtspServer.RTSPMediaFactory()
	factory.set_launch('( v4l2src device=/dev/video2 ! video/x-raw, format=YUY2, \
			    width=640, height=480, framerate=30/1 ! nvvidconv ! \
			    nvv4l2h264enc insert-sps-pps=1 idrinterval=30 insert-vui=1 ! \
			    rtph264pay name=pay0 )')
	mounts.add_factory("/main", factory)
	server.attach(None)
	print("Stream ready at rtsp://127.0.0.1:8554/main")
	mainloop.run()

    # WebSocket Connection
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
	print(msg)
	Core.ws.send(json.dumps(msg))
        rospy.loginfo("[Core] connected to websocket")

    def on_close(self, ws):
        Core.WSconnected = False
        self.websocket()

    def on_message(self, ws, message):
        self.process_command(message)

    def on_error(self, ws, error):
        print("[Core] websocket error", error)

    # Component callbacks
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
	    print(gps_msg)
            Core.ws.send(json.dumps(gps_msg))
	    time.sleep(5)

    def write_data(self, value):
        byte_value = self.string_to_bytes(value)
        print("start")
        smbus.SMBus(1).write_i2c_block_data(
            BUS_ADDRESS, 0x00, byte_value
        )
        print("end")
        return -1

    @staticmethod
    def string_to_bytes(val):
        return [ord(c) for c in val]

    # Subscribers
    def init_subscribers(self):
        rospy.Subscriber(GPS_TOPIC, NavSatFix, self.gps_callback)

    # Process Command
    def process_command(self, cmd):
        cmd = json.loads(cmd)
        x = int(cmd.get("x", 0) * 100)
        y = int(cmd.get("y", 0) * 100)
        print(x, y)
        arg = "{},{}".format(x, y)
        self.write_data(arg)

# Main
if __name__ == "__main__":
    start = Core()
    print("The core has been successfully started!")
