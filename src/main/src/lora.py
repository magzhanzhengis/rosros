#!/usr/bin/env python
import serial 
import rospy
from std_msgs.msg import Char

seriar = serial.Serial(port="/dev/ttyUSB0", baudrate=115200)

def talker():
    rospy.init_node('talker', anonymous=True)
    pub = rospy.Publisher('/wasd', Char, queue_size=1)
    while not rospy.is_shutdown():
        value = seriar.readline()
        ser = str(value, 'UTF-8')
        ch = ''
        if ser == 'c+00000+10000\n':
              ch = 'w'
        elif ser == 'c-10000+00000\n':
             ch = 'a'
        elif ser == 'c+10000+00000\n':
            ch = 'd'
        elif ser == 'c+00000-10000\n':
            ch = 's'
        else:
            ch = 'h'
        pub.publish(ord(ch))

talker()
