#!/usr/bin/env python3

# Imports
import asyncio
import rospy
import json
import smbus
import time
import math

import odrive
from odrive.enums import *
from odrive.utils import dump_errors
from typing import Dict, Tuple, Any, Union

from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Char, Float64
from geometry_msgs.msg import Twist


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
        # self._connect_to_odrive()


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

        # for axis_id in self.axes:
        #     self._set_state(axis_id, AXIS_STATE_CLOSED_LOOP_CONTROL)

    # def _check_connected(self):
    #     assert self.odrv_X is not None and not isinstance(self.odrv_X, list)
    #     assert self.odrv_Y is not None and not isinstance(self.odrv_Y, list)
    #     assert self.axes is not None
	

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
		self.auto = 0
		self.motor_is_connected = False
		self.arm = Odrive_Arm("207039925453", "207C398D5453")
		self.vel = 30
		self.go_to_close_loop()

		# self.move_auto()
		# self.auto = 1
		
		self.init_subscribers()
		rospy.spin()

	def init_subscribers(self):
		rospy.Subscriber("/distance", Float64, self.dist_callback)
		rospy.Subscriber("/cmd_vel", Twist, self.handle_control)
		#rospy.Subscriber(GPS_TOPIC, NavSatFix, self.gps_callback)
		#LoRa subscribers
		rospy.Subscriber(MOVE_TOPIC, Char, self.movement_callback)
		
		rospy.spin()

	def go_to_close_loop(self):
		for axis_id in self.arm.axes:
			while self.arm.axes[axis_id].current_state != 1 and self.arm.axes[axis_id].current_state != 8:
				print( self.arm.axes[axis_id].current_state )
				time.sleep(1)
			self.arm._set_state(axis_id, AXIS_STATE_CLOSED_LOOP_CONTROL)
		print(1)

	def check_connected(self):
		try:
			assert self.arm.odrv_X is not None and not isinstance(self.arm.odrv_X, list)
			assert self.arm.odrv_Y is not None and not isinstance(self.arm.odrv_Y, list)

			# Check if ODrive responds
			assert self.arm.odrv_X.vbus_voltage > 0, "ODrive X is not responding"
			assert self.arm.odrv_Y.vbus_voltage > 0, "ODrive YZ is not responding"

			# Ensure axes are available
			for axis_id, axis in self.arm.axes.items():
				assert axis is not None, f"Axis {axis_id} is not available"

			return True  # ODrive is connected

		except Exception as e:
			print(f"ODrive connection check failed: {e}")
			return False  # ODrive is not connected

	def move_auto(self):
		for i in range(3):
			self.arm.move([self.vel,self.vel,self.vel,self.vel])
			time.sleep(2)
			self.arm.move([-self.vel,-self.vel,self.vel,self.vel])
			time.sleep(i)
		self.arm.move([0,0,0,0])

	def gps_callback(self, data):
		gps_data = {"latitude": data.latitude, "longitude": data.longitude}
		gps_msg = {"action": "send", "message": json.dumps(gps_data)}
		# self.interface.sendText(gps_msg)


	def movement_callback(self, data):
		connected = self.check_connected()
		if connected == False:
			self.arm._connect_to_odrive()
			self.go_to_close_loop()

		print( data.data )

		self.move = data.data
		print( self.move )
		if chr(self.move) == 'u' and self.vel <= 70:
			self.vel += 10
		elif chr(self.move) == 'j' and self.vel >= 10:
			self.vel -= 10
		
		if chr(self.move) == 'w':
			self.arm.move([-self.vel,-self.vel/2,self.vel,self.vel])
		elif chr(self.move) == 'a':
			self.arm.move([self.vel,self.vel/2,self.vel,self.vel])
		elif chr(self.move) == 's':
			self.arm.move([self.vel,self.vel/2,-self.vel,-self.vel])
		elif chr(self.move) == 'd':
			self.arm.move([-self.vel,-self.vel/2,-self.vel,-self.vel])
		elif chr(self.move) == 'h':
			self.arm.move([0,0,0,0])
		else:
			if self.move == 2:
				self.auto = 0
				self.arm.move([0,0,0,0])

		self.print_curr()

	def print_curr(self):
		for axis_id, axis in self.arm.axes.items():
			Iq = axis.motor.current_control.Iq_measured
			# I_rms = math.sqrt((Ia**2 + Ib**2 + Ic**2) / 3)
			# print(f"{axis_id} DURING RMS Current: {I_rms:.2f} A")
			print(f"{axis_id}: Iq DURING {Iq}\n")

            
	def dist_callback(self, data):
		dist = data.data
		if dist == -1 and self.auto == 1:
			self.arm.move([self.vel/2,self.vel,self.vel,self.vel])
		elif ( dist <= self.vel and self.auto == 1 ):
			self.turn = 0
			self.arm.move([0,0,0,0])
		elif self.auto == 1:
			self.turn = 1
			self.arm.move([-self.vel/2,-self.vel,self.vel,self.vel])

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
		left_speed = 100 * y
		right_speed = 100 * y
		if x != 0:
			left_speed += 100 * x
			right_speed -= 100 * x
		#self.arm.move((-right_speed, -right_speed, left_speed, left_speed))


	# Handling controls from the Console
	def handle_control(self, twist_msg):
		#cmd = json.loads(cmd)
		#control_data = cmd.get('control', {})
		# x = int(control_data.get("x", 0) * 100)
		# y = int(control_data.get("y", 0) * 100)
		x = int(twist_msg.linear.x)
		y = int(twist_msg.linear.y)
		#x = int(control_data.get("x", 0))
		#y = int(control_data.get("y", 0))
		print(x, y)
		self.odrive_control(x, y)
		# arg = "{},{}".format(x, y)
		# self.i2c_write(arg)

	# def spin(self):
	# 	while not rospy.is_shutdown():
	# 		self.print_curr()
	# 		rospy.Rate(1).sleep()

if __name__ == "__main__":
	core = Core()
	# core.spin()
	# loop = asyncio.new_event_loop()
	# asyncio.set_event_loop(loop)
	# loop.stop()

# odrv0.axis0.requested_state = AXIS_STATE_IDLE
# odrv0.axis1.requested_state = AXIS_STATE_IDLE
# odrv1.axis0.requested_state = AXIS_STATE_IDLE
# odrv1.axis1.requested_state = AXIS_STATE_IDLE


# odrv0.axis0.controller.input_vel = 0
# odrv0.axis1.controller.input_vel = 0
# odrv1.axis0.controller.input_vel = 0
# odrv1.axis1.controller.input_vel = 0