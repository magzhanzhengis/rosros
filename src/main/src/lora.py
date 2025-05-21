#!/usr/bin/env python3
import serial
import time
import os
import rospy
from std_msgs.msg import Char

# Use custom port or default
port = "/dev/ttyUSB0"  # change to "/dev/ttyLORA" if using udev rule
baudrate = 115200
seriar = None

def find_lora():
    global seriar
    rospy.loginfo(f"Waiting for {port} to become available...")

    while not rospy.is_shutdown():
        if os.path.exists(port):
            try:
                seriar = serial.Serial(port=port, baudrate=baudrate)
                rospy.loginfo(f"Connected to {port}")
                return
            except serial.SerialException as e:
                rospy.logwarn(f"Error connecting to {port}: {e}")
        else:
            rospy.logwarn(f"{port} not found. Retrying in 1 second...")
        time.sleep(1)

def check_lora():
    global seriar
    if seriar is not None:
        if not os.path.exists(port) or not seriar.is_open:
            rospy.logwarn("LoRa disconnected. Reconnecting...")
            pub.publish(ord('h'))  # Publish 's' on disconnect
            try:
                seriar.close()
            except:
                pass
            seriar = None
            find_lora()

def parse_message(ser):
    ser = ser.strip()  # remove \n and extra spaces
    mapping = {
        'forward': 'w',
        'left': 'a',
        'right': 'd',
        'back': 's',
        'stop': 'h',
        'up': 'u',
        'down': 'j',
        '1': '1',
        '2': '2',
        # Add more mappings as needed
        # 'ARM_ON': 'o',
        # 'ARM_OFF': 'f',
        # 'REBOOT': 'r',
        # 'GRIPPER_OPEN': 'g',
        # 'GRIPPER_CLOSE': 'c',
        # 'GRIPPER_STOP': 't',
        # 'x': 'x',
        # 'y': 'y',
        # 'z': 'z',
        # 'l': 'l',
        # 'idle': 'i',
    }
    return mapping.get(ser, '')

def talker():
    global seriar
    rospy.init_node('MOVE_MOVE', anonymous=True)
    pub = rospy.Publisher('/wasd', Char, queue_size=1)

    find_lora()  # initial connect

    rate = rospy.Rate(50)  # 50 Hz loop
    last_msg_time = time.time()
    last = ""  

    while not rospy.is_shutdown():
        check_lora()

        if seriar is not None:
            try:
                if seriar.in_waiting:
                    value = seriar.readline()
                    ser = str(value, 'UTF-8')
                    ch = parse_message(ser)
                    last_msg_time = time.time()
                    if ch and last != ch:
                        pub.publish(ord(ch))
                        last = ch
            except Exception as e:
                rospy.logerr(f"Serial read error: {e}")
                try:
                    seriar.close()
                except:
                    pass
                seriar = None
                pub.publish(ord('h'))
                last = 'h'
                find_lora()  # reconnect safely

        # Publish 'h' if no new message for 2 seconds
        if time.time() - last_msg_time > 2.0 and last != 'h':
            pub.publish(ord('h'))
            last = 'h'
        rate.sleep()

# talker()
if __name__ == "__main__":
    try:
        talker()
    except rospy.ROSInterruptException:
        pass
