#!/usr/bin/env python3

# Imports
import asyncio
import rospy
import json
import smbus
import time

import odrive
from odrive.enums import *
from odrive.utils import dump_errors
from typing import Dict, Tuple, Any, Union

from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Char, Float64


# Define constants
GPS_TOPIC = "/fix"
MOVE_TOPIC = "/wasd"
BUS_ADDRESS = 0x08


class Odrive_Arm:
    """
    Wrapper for the two odrive controllers.
    """

    def __init__(self, serial_X: str, serial_YZ: str):
        self.serial_X = serial_X
        self.serial_YZ = serial_YZ
        self.axes = {}  # Initialize axes dictionary
        self._connect_to_odrive()


    def _connect_to_odrive(self):
        print("finding YZ odrive...")
        self.odrv_Y = odrive.find_any(serial_number=self.serial_YZ)
        assert self.odrv_Y is not None and not isinstance(self.odrv_Y, list)

        print("finding X odrive...")
        self.odrv_X = odrive.find_any(serial_number=self.serial_X)
        assert self.odrv_X is not None and not isinstance(self.odrv_X, list)

        self.axes = {
            "X": self.odrv_X.axis0,
            "A": self.odrv_X.axis1,
            "Y": self.odrv_Y.axis1,
            "Z": self.odrv_Y.axis0,
        }
        print("ODrives are connected, dumping previous errors")
        print("YZ Odrive Errors:")
        dump_errors(self.odrv_Y, True)
        print("X Odrive Errors:")
        dump_errors(self.odrv_X, True)
        print("\nOdrive errors are here\n")
        for axis_id in self.axes:
            self._set_state(axis_id, AXIS_STATE_CLOSED_LOOP_CONTROL)

    def _check_connected(RTCPeerConnectionself):
        assert self.odrv_X is not None and not isinstance(self.odrv_X, list)
        assert self.odrv_Y is not None and not isinstance(self.odrv_Y, list)
        assert self.axes is not None

    def move_axis(self, axis_id: str, velocity: float):
        assert axis_id in self.axes
        print(f"axis[{axis_id}]")
        try:
            self.axes[axis_id].controller.input_vel = velocity
        except AttributeError:
            pass

    def move(self, vel: Tuple[float, float, float, float]):
        for axis_id, velocity in zip(self.axes.keys(), vel):
            self.move_axis(axis_id, velocity)

    def _set_state(self, axis_id: str, state):
        assert axis_id in self.axes
        axis = self.axes[axis_id]
        print(axis_id)
        axis.requested_state = state

    def _hold(self):
        for axis_id in self.axes:
            self._set_state(axis_id, AXIS_STATE_IDLE)

# Core class
class Core:

	def __init__(self):
		rospy.init_node("core", anonymous=True)
		rospy.loginfo("ROS node initialized.")
		# Odrive interface
		self.turn = 0
		self.arm = Odrive_Arm("207039925453", "207C398D5453")

		
		self.init_subscribers()
		rospy.spin()


	def init_subscribers(self):
		# rospy.Subscriber("/distance", Float64, self.dist_callback)
		rospy.Subscriber(MOVE_TOPIC, Char, self.movement_callback)
		#rospy.Subscriber(GPS_TOPIC, NavSatFix, self.gps_callback)
		rospy.spin()
		#LoRa subscribers


	def gps_callback(self, data):
		gps_data = {"latitude": data.latitude, "longitude": data.longitude}
		gps_msg = {"action": "send", "message": json.dumps(gps_data)}
		# self.interface.sendText(gps_msg)


	def movement_callback(self, data):
		self.move = data.data
		print( self.move )
		if chr(self.move) == 'w':
			self.arm.move([50,50,-50,-50])
		elif chr(self.move) == 'a':
			self.arm.move([50,50,50,50])
		elif chr(self.move) == 's':
			self.arm.move([-50,-50,50,50])
		elif chr(self.move) == 'd':
			self.arm.move([-50,-50,-50,-50])
		else:
			self.arm.move([0,0,0,0])

	def dist_callback(self, data):
		dist = data.data
		if ( dist == -1 ):
			if ( self.turn == 1 ):
				self.turn = 0
				self.arm.move([0,0,0,0])
		elif ( dist <= 40 ):
			self.turn = 0
			self.arm.move([0,0,0,0])
		else:
			self.turn = 1
			self.arm.move([50,50,-50,-50])

	def on_error(self, error):
		rospy.logerr("[Core] websocket error", error)


	# I2C connection to Arduino
	def i2c_write(self, value):
		byte_value = [ord(c) for c in value]
		print("start")
		smbus.SMBus(8).write_i2c_block_data(
			BUS_ADDRESS, 0x00, byte_value
		)
		print("end")
		return -1


	# ODrive Motor control
	def odrive_control(self, x, y):
		left_speed = 500 * y
		right_speed = 500 * y
		if x != 0:
			left_speed += 500 * x
			right_speed -= 500 * x
		#self.arm.move((-right_speed, -right_speed, left_speed, left_speed))


	# Handling controls from the Console
	def handle_control(self, cmd):
		cmd = json.loads(cmd)
		control_data = cmd.get('control', {})
		# x = int(control_data.get("x", 0) * 100)
		# y = int(control_data.get("y", 0) * 100)
		x = int(control_data.get("x", 0))
		y = int(control_data.get("y", 0))
		print(x, y)
		self.odrive_control(x, y)
		# arg = "{},{}".format(x, y)
		# self.i2c_write(arg)


if __name__ == "__main__":
	core = Core()

	loop = asyncio.new_event_loop()
	asyncio.set_event_loop(loop)
	loop.stop()
