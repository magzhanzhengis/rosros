#!/usr/bin/env python3

from evdev import InputDevice, categorize, ecodes
from std_msgs.msg import Char 
import rospy

# Find your device (example: /dev/input/event6)
device = InputDevice('/dev/input/event8')  # change as needed

print(f"Reading from: {device.name}")

rospy.init_node('MOVE_MOVE', anonymous=True)
pub = rospy.Publisher('/wasd', Char, queue_size=1)

for event in device.read_loop():
        if event.type == ecodes.EV_KEY or event.type == ecodes.EV_ABS:
            print(event.code, event.value)
            if ( event.code == 17 ):
                if( event.value == -1 ):
                    pub.publish(ord('w'))
                elif( event.value == 1 ):
                    pub.publish(ord('s'))
                else:
                    pub.publish(ord('h'))
            else:
                if ( event.value == -1 ):
                    pub.publish(ord('a'))
                elif ( event.value == 1 ):
                    pub.publish(ord('d'))
                else:
                    pub.publish(ord('h'))

                    
rate = rospy.Rate(50)
rate.sleep()