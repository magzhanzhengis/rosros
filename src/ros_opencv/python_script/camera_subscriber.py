#!/usr/bin/env python3

import cv2  # This package should come first, changing it will result in a bug
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import socket

subscriberNodeName = 'camera_sensor_subscriber'
topicName = 'video_topic'

rospy.init_node(subscriberNodeName, anonymous=True)

HOST = '10.42.0.97'
PORT = 9000
client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
client_socket.connect((HOST, PORT))

bridgeObject = CvBridge()


def callback(message):
    try:
        rospy.loginfo("Received a video message/frame")
        convertedFrameBackToCV = bridgeObject.imgmsg_to_cv2(message)

        _, buffer = cv2.imencode('.jpg', convertedFrameBackToCV)


        camera_id="camera1"
        camera_id_bytes = camera_id.encode('utf-8')
        data = camera_id_bytes + b'|'+buffer.tobytes()

        data_len = len(buffer)
        client_socket.sendall(data_len.to_bytes(4, byteorder='big'))

        client_socket.sendall(data)

        rospy.loginfo("Image Sent to the Console")

    except Exception as e:
        rospy.logerr("An error occurred while processing the image: %s", str(e))


rospy.Subscriber(topicName, Image, callback)

try:
    rospy.spin()
finally:
    client_socket.close()
