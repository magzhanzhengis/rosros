#!/usr/bin/env python3
import serial 
import rospy
from std_msgs.msg import Char

# seriar = serial.Serial(port="/dev/ttyLORA", baudrate=115200)
seriar = serial.Serial(port="/dev/ttyUSB0", baudrate=115200)

#msg for showing that the arm is connected "ARM_CONNECTED"
#for error "ARM_ERROR"
# def send_via_lora(msg):
#     # seriar.write(msg)
#     print(msg)


def talker():
    rospy.init_node('MOVE MOVE', anonymous=True)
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
        elif ser == 'c+00000+00000\n':
            ch = 'h'
        elif ser == '1':
            ch = '1'
        elif ser == '2':
            ch = '2'
        elif ser == 'ARM_ON\n':
            ch = 'o'
        elif ser == 'ARM_OFF\n':
            ch = 'f'
        elif ser == 'REBOOT\n':
            ch = 'r'
        elif ser == 'GRIPPER_OPEN\n':
            ch = 'g'
        elif ser == 'GRIPPER_CLOSE\n':
            ch = 'c'
        elif ser == 'GRIPPER_STOP\n':
            ch = 't'
        elif ser == 'x\n':
            ch = 'x'
        elif ser == 'y\n':
            ch = 'y'
        elif ser == 'z\n':
            ch = 'z'
        elif ser == 'l\n':
            ch = 'l'
        elif ser == 'idle\n':
            ch = 'i'
        pub.publish(ord(ch))

talker()
