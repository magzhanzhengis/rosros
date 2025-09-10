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

import csv
import os
import re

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

        # for axis_id in self.axes:
        #     self._set_state(axis_id, AXIS_STATE_CLOSED_LOOP_CONTROL)

    # def _check_connected(self):
    #     assert self.odrv_X is not None and not isinstance(self.odrv_X, list)
    #     assert self.odrv_Y is not None and not isinstance(self.odrv_Y, list)
    #     assert self.axes is not None
	

    def move_axis(self, axis_id: str, velocity: float):
        assert axis_id in self.axes
        # print(f"axis[{axis_id}]")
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
		# self.arm = Odrive_Arm("316932743431", "316932743431")
		self.vel = 30
		self.go_to_close_loop()

		# self.move_auto()
		self.auto = 0

		self.csv_file = None
		self.csv_writer = None
		self.meta_filename = "current_log.txt"

		self.file_name = self.load_last_filename()
		self.set_output_file(self.file_name)

		self.manual = 0
		self.nav = 1
		self.done = 1
		self.old = rospy.Time.now()
		self.turn = 1
		self.need = 1
		
		self.init_subscribers()
		# rospy.spin()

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
			self.file_name = self.load_last_filename()
			self.set_output_file(self.file_name)

		print( data.data )

		self.move = data.data
		print( self.move )
		if chr(self.move) == 'u' and self.vel < 70:
			self.vel += 10
		elif chr(self.move) == 'j' and self.vel > 30:
			self.vel -= 10
		
		if chr(self.move) == 'w':
			self.arm.move([self.vel,self.vel,-self.vel,-self.vel/2])
		elif chr(self.move) == 'a':
			self.arm.move([-self.vel,-self.vel,-self.vel,-self.vel/2])
		elif chr(self.move) == 's':
			self.arm.move([-self.vel,-self.vel,self.vel,self.vel/2])
		elif chr(self.move) == 'd':
			self.arm.move([self.vel,self.vel,self.vel,self.vel/2])
		elif chr(self.move) == 'h':
			self.arm.move([0,0,0,0])
		else:
			if self.move == 2:
				self.auto = 0
				self.arm.move([0,0,0,0])
            
	def dist_callback(self, data):
		dist = data.data
		if dist == -1 and self.nav == 0 and self.manual == 1:
			if self.turn == 0:
				self.arm.move([self.vel,self.vel,-self.vel,-self.vel/2])
				if rospy.Time.now() - self.old >= self.need:
					self.arm.move([0,0,0,0])
					self.need += 1
					self.turn = 0
					self.old = rospy.Time.now()
			else:
                            self.arm.move([-self.vel,-self.vel,-self.vel,-self.vel/2])	
                            if rospy.Time.now() - self.old >= self.need:
                                self.arm.move([0,0,0,0])
                                self.turn = 1
                                self.old = rospy.Time.now()
		# need to add that it can move only after the nav is done, but still need to think
		elif dist > 0 and self.done == 0:
			self.need = 1
			self.turn = 1
			self.nav = 1
			self.done = 1
			self.manual = 0
			self.arm.move([0,0,0,0])
			self.old = rospy.Time.now()
			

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
		left_speed = 50 * x
		right_speed = 50 * x
		if y != 0:
			left_speed -= 50 * y
			right_speed += 50 * y
		self.arm.move([left_speed, left_speed, -right_speed, -right_speed/2])


	# Handling controls from the Console
	def handle_control(self, twist_msg):
		#cmd = json.loads(cmd)
		#control_data = cmd.get('control', {})
		# x = int(control_data.get("x", 0) * 100)
		# y = int(control_data.get("y", 0) * 100)
		x = twist_msg.linear.x
		y = twist_msg.angular.z
		#x = int(control_data.get("x", 0))
		#y = int(control_data.get("y", 0))
		print(x, y)
		if ( x == 0 and y == 0 ):
			if self.done == 0:
				self.nav = 0
		else:
			self.manual = 1
			self.done = 0
		self.odrive_control(x, y)
		# arg = "{},{}".format(x, y)
		# self.i2c_write(arg)

	def increment_log_filename(self, filename):
		match = re.match(r"(log)(\d+)(\.csv)?", filename)
		if match:
			prefix = match.group(1)  # 'log'
			number = int(match.group(2))  # 1 → 2
			extension = match.group(3) if match.group(3) else '.csv'
			return f"{prefix}{number + 1}{extension}"
		else:
			# If no number found, default to log1.csv
			return "log1.csv"

	def load_last_filename(self):
		if os.path.exists(self.meta_filename):
			with open(self.meta_filename, 'r') as f:
				filename = f.read().strip()
				if filename:
					return filename
		return "log1.csv"  # Default if none saved

	def save_current_filename(self, filename):
		with open(self.meta_filename, 'w') as f:
			f.write(filename)

	def set_output_file(self, filename):
		if self.csv_file:
			self.csv_file.close()
		self.csv_file = open(filename, mode='a', newline='')
		self.csv_writer = csv.writer(self.csv_file)

		# Write header if file is empty
		if os.path.getsize(filename) == 0:
			self.csv_writer.writerow(['timestamp', 'axis', 'Iq', 'Id', 'Iq_setpoint', 'Id_setpoint', 'velocity'])

		self.file_name = self.increment_log_filename(filename)
		self.save_current_filename(self.file_name)
		rospy.loginfo(f"Switched logging to {filename}")

	def spin(self):
		rate = rospy.Rate(1) 
		while not rospy.is_shutdown():
			timestamp = rospy.get_time() % 60
			for axis_name, axis in self.arm.axes.items():
				if axis is None:
					continue
				try:
					iq = axis.motor.current_control.Iq_measured
					id = axis.motor.current_control.Id_measured
					iq_setpoint = axis.motor.current_control.Iq_setpoint
					id_setpoint = axis.motor.current_control.Id_setpoint
					velocity = axis.encoder.vel_estimate
					self.csv_writer.writerow([timestamp, axis_name, iq, id, iq_setpoint, id_setpoint, velocity])
					self.csv_file.flush()  # Ensure it writes immediately
				except Exception as e:
					rospy.logwarn(f"Error logging current for {axis_name}: {e}")
			rospy.loginfo(f"Current logged")
			rate.sleep()
			

if __name__ == "__main__":
	core = Core()
	#ros.spin()
	# loop = asyncio.new_event_loop()
	# asyncio.set_event_loop(loop)
	# loop.stop()
