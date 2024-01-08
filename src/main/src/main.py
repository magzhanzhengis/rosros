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
import websockets
from sensor_msgs.msg import Image, NavSatFix
from cv_bridge import CvBridge, CvBridgeError
from aiortc import (
    RTCIceCandidate,
    RTCPeerConnection,
    RTCSessionDescription,
    VideoStreamTrack,
)
from aiortc.contrib.signaling import object_from_string, object_to_string
from aiortc.contrib.media import MediaRelay
from av import VideoFrame

# Define constants
CAMERA_TOPIC = "/usb_cam/image_raw"
GPS_TOPIC = "/fix"
WEBSOCKET_ADDR = "wss://mrbwjuh5n3.execute-api.eu-north-1.amazonaws.com/prod"
BUS_ADDRESS = 0x08


# Video stream track
class VideoFileTrack(VideoStreamTrack):
    def __init__(self):
        super().__init__()
        self.cap = cv2.VideoCapture("/home/az/Desktop/test.mp4")

    async def recv(self):
        ret, frame = self.cap.read()
        if not ret:
            raise EOFError("End of video file")
        new_frame = VideoFrame.from_ndarray(frame, format="bgr24")
        pts, time_base = await self.next_timestamp()
        new_frame.pts = pts
        new_frame.time_base = time_base
        return new_frame


# Core class
class Core:
    # Constructor
    def __init__(self):
        rospy.init_node("core", anonymous=True)
        rospy.loginfo("ROS node initialized.")
        self.image_track = VideoFileTrack()
        self.pc = RTCPeerConnection()
        self.ws = None
        self.bridge = CvBridge()
        self.relay = MediaRelay()
        self.init_subscribers()

    # Initialize ROS subscribers
    def init_subscribers(self):
        rospy.Subscriber(CAMERA_TOPIC, Image, self.camera_callback)
        rospy.Subscriber(GPS_TOPIC, NavSatFix, self.gps_callback)

    # Camera callback
    def camera_callback(self, data):
        frame = self.bridge.imgmsg_to_cv2(data, "bgr8")
        self.image_track.frame = frame

    # GPS callback
    def gps_callback(self, data):
        if self.ws:
            gps_data = {"latitude": data.latitude, "longitude": data.longitude}
            gps_msg = {"action": "send", "message": json.dumps(gps_data)}
            asyncio.run_coroutine_threadsafe(
                self.ws.send(json.dumps(gps_msg)), self.loop
            )

    # Convert candidate from SDP
    def candidate_from_sdp(self, cand) -> RTCIceCandidate:
        print("candidate recieved: ", cand)
        sdp = cand["candidate"]
        bits = sdp.split()
        assert len(bits) >= 8

        candidate = RTCIceCandidate(
            component=int(bits[1]),
            foundation=bits[0],
            ip=bits[4],
            port=int(bits[5]),
            priority=int(bits[3]),
            protocol=bits[2],
            type=bits[7],
            sdpMid=cand["sdpMid"],
            sdpMLineIndex=cand["sdpMLineIndex"],
        )

        for i in range(8, len(bits) - 1, 2):
            if bits[i] == "raddr":
                candidate.relatedAddress = bits[i + 1]
            elif bits[i] == "rport":
                candidate.relatedPort = int(bits[i + 1])
            elif bits[i] == "tcptype":
                candidate.tcpType = bits[i + 1]
        print("candidate after processing: ", candidate)
        return candidate

    # WebRTC initialization
    async def setup_webrtc(self):
        self.track = VideoFileTrack()
        self.pc.addTrack(self.track)
        await self.pc.setLocalDescription(await self.pc.createOffer())
        msg = {
            "action": "send",
            "message": json.dumps(
                {"webrtc_offer": json.loads(object_to_string(self.pc.localDescription))}
            ),
        }
        await self.ws.send(json.dumps(msg))

    # WebSocket initialization
    async def init_websocket(self):
        async with websockets.connect(WEBSOCKET_ADDR) as ws:
            self.ws = ws
            await self.setup_webrtc()
            async for message in ws:
                await self.on_message(message)

    # WebSocket message handler
    async def on_message(self, message):
        data = json.loads(message)
        if "webrtc_answer" in data:
            await self.pc.setRemoteDescription(
                object_from_string(json.dumps(data["webrtc_answer"]))
            )
        elif "webrtc_candidate" in data:
            cand = data["webrtc_candidate"]
            print("Typeof cand: ", type(cand))
            obj = self.candidate_from_sdp(cand)
            await self.pc.addIceCandidate(obj)
        elif "control" in data:
            self.handle_control(message)

    # I2C connection to Arduino
    def i2c_write(self, value):
        byte_value = [ord(c) for c in value]
        print("start")
        smbus.SMBus(8).write_i2c_block_data(BUS_ADDRESS, 0x00, byte_value)
        print("end")
        return -1

    # Handling controls from the Console
    def handle_control(self, cmd):
        cmd = json.loads(cmd)
        print(cmd)
        control_data = cmd.get("control", {})
        x = int(control_data.get("x", 0) * 100)
        y = int(control_data.get("y", 0) * 100)
        print(x, y)
        arg = "{},{}".format(x, y)
        self.i2c_write(arg)
        print(arg)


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
    rospy.spin()
    loop.stop()
