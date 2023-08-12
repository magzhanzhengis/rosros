#!/usr/bin/env python

import rospy
import json
import websocket
import cv2
import base64
import smbus

from sensor_msgs.msg import Image, Imu, NavSatFix
from cv_bridge import CvBridge

from msgs.states import state
from enums.commands import COMMAND_TYPE

# Constants
CAMERA_TOPIC = "/csi_cam_0/image_raw"
IMU_TOPIC = "/imu/data"
GPS_TOPIC = "/fix"
WEBSOCKET_ADDR = "ws://34.88.182.215:9090/"
bytevalue = 0x08
bus = smbus.SMBus(1)
address = 0x08

debug = True


class core:
    WSconnected = False
    server_ip = "34.88.182.215"
    server_port = "9090"
    WS_url = "ws://" + server_ip + ":" + server_port + "/"
    ws = None

    def __init__(self):
        rospy.init_node("core", anonymous=True)
        core.init_subscribers()
        core.websocket()

        rospy.spin()

    # WebSocket Connection
    @staticmethod
    def websocket():
        if not core.WSconnected:
            WS_url = "ws://" + core.server_ip + ":" + core.server_port
            core.ws = websocket.WebSocketApp(
                WS_url,
                on_message=core.on_message,
                on_error=core.on_error,
                on_close=core.on_close,
            )
            core.ws.on_open = core.on_open
            core.ws.run_forever(ping_interval=13, ping_timeout=10)

    # WebSocket callbacks
    @staticmethod
    def on_open(ws):
        core.WSconnected = True
        rospy.loginfo("[Core] connected to websocket")

    @staticmethod
    def on_close(ws):
        core.WSconnected = False
        core.websocket()

    @staticmethod
    def on_message(ws, message):
        core.process_command(message)

    @staticmethod
    def on_error(ws, error):
        print("[Core] websocket error", error)

    # Component callbacks
    @staticmethod
    def camera_callback(data):
        bridge = CvBridge()
        cv_image = bridge.imgmsg_to_cv2(data, "bgr8")
        _, jpeg_image = cv2.imencode(".jpg", cv_image)
        response = {"camera": base64.b64encode(jpeg_image)}
        if core.WSconnected:
            core.ws.send(json.dumps(response))

    @staticmethod
    def imu_callback(data):
        state.avx = data.linear_acceleration.x
        state.avy = data.linear_acceleration.y
        state.avz = data.linear_acceleration.z

        state.qox = data.orientation.x
        state.qoy = data.orientation.y
        state.qoz = data.orientation.z
        state.qow = data.orientation.w

        state.avx = data.angular_velocity.x
        state.avy = data.angular_velocity.y
        state.avz = data.angular_velocity.z

    @staticmethod
    def gps_callback(data):
        state.gps_lat = data.latitude
        state.gps_lon = data.longitude
        state.gps_alt = data.altitude
        if core.WSconnected:
            gps_data = {
                "gps": {
                    "latitude": data.latitude,
                    "longitude": data.longitude,
                    "altitude": data.altitude,
                }
            }
            core.ws.send(json.dumps(gps_data))

    @staticmethod
    def writeData(value):
        byteValue = core.StringToBytes(value)
        print("start")
        bus.write_i2c_block_data(
            address, 0x00, byteValue
        )  # first byte is 0=command byte.. just is.
        print("end")
        return -1

    @staticmethod
    def StringToBytes(val):
        retVal = []
        for c in val:
            retVal.append(ord(c))
        return retVal

    # Subscribers
    @staticmethod
    def init_subscribers():
        # rospy.Subscriber(CAMERA_TOPIC, Image, core.camera_callback)
        rospy.Subscriber(IMU_TOPIC, Imu, core.imu_callback)
        rospy.Subscriber(GPS_TOPIC, NavSatFix, core.gps_callback)

    # Process Command
    @staticmethod
    def process_command(cmd):
        cmd = json.loads(cmd)
        x = int(cmd["x"] * 100)
        y = int(cmd["y"] * 100)
        print(x, y)
        arg = "{},{}".format(x, y)
        core.writeData(arg)


# Main
start = core()
print("The core has been successfully started!")
