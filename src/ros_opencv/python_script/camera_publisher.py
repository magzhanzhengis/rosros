#!/usr/bin/env python3

import rospy

import cv2  # this package should come first, changing it will result in a bug
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
publisherNodeName='camera_sensor_publisher'
topicName='video_topic'

rospy.init_node(publisherNodeName, anonymous=True)
publisher=rospy.Publisher(topicName, Image, queue_size=60)
rate = rospy.Rate(0.5)

videoCaptureObject = cv2.VideoCapture(0, cv2.CAP_V4L2)
bridgeObject = CvBridge()



while not rospy.is_shutdown():
    ret, frame = videoCaptureObject.read()


    if not ret:
        rospy.logwarn("Failed to capture frame")
        continue
    try:
        msg = bridgeObject.cv2_to_imgmsg(frame, "bgr8")
        publisher.publish(msg)
        rospy.loginfo("Video frame captured and published")
    except Exception as e:
        rospy.logerr(f"Error publishing video frame: {e}")
    rate.sleep()

videoCaptureObject.release()