#!/usr/bin/env python3

import rospy

import cv2 # this package should come first, changing it will result in a bug
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

subscriberNodeName='camera_sensor_subscriber'
topicName='video_topic'


def callback(message):
    bridgeObject = CvBridge()
    rospy.loginfo("Received a video message/frame")
    convertedFrameBackToCV = bridgeObject.imgmsg_to_cv2(message)
    cv2.imshow("camera", convertedFrameBackToCV)
    cv2.waitKey(1)


rospy.init_node(subscriberNodeName, anonymous=True)
rospy.Subscriber(topicName, Image, callback)
rospy.spin()
cv2.destroyAllWindows()