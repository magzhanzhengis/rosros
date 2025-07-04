#!/usr/bin/env python3
import odrive
import os
import time
from odrive.utils import dump_errors
from odrive.enums import AXIS_STATE_FULL_CALIBRATION_SEQUENCE, AXIS_STATE_CLOSED_LOOP_CONTROL, AXIS_STATE_IDLE, CONTROL_MODE_POSITION_CONTROL, INPUT_MODE_POS_FILTER, INPUT_MODE_TRAP_TRAJ, AXIS_STATE_HOMING
import serial 
import time
import csv
import pandas as pd
import rospy
import threading
from functools import partial
from sensor_msgs.msg import Joy
import Jetson.GPIO as GPIO
from fibre.libfibre import EmptyInterface

import numpy as np
import ikpy.chain

URDF_PATH = "/home/jetson/ros/src/main/src/ARM.urdf"

port = "/dev/arduinoMega" 
baudrate = 9600
arduino_serial = None

EN = 29
PWML1 = 31
PWML2 = 33
#msg for showing that the arm is connected "ARM_CONNECTED"
#for error "ARM_ERROR"
# def send_via_lora(msg):
#     seriar.write(msg)

def move(chain, x=0, y=0, z=0, base=0, shoulder=0, elbow=0):
    PREV_ANGLES = np.radians([0, base, shoulder, elbow, 0])
    previous_position = chain.forward_kinematics([0, 0, 0, 0, 0])
    previous_position[:3, 3] += [x, y, z]
    target_angles = chain.inverse_kinematics_frame(target=previous_position, initial_position=PREV_ANGLES)
    return np.round(np.degrees(target_angles), 4)[1:4]

class ArmController:
    def __init__(self, serial_first: str, serial_second: str, serial_third: str):
        self.current_position = [0, 0, 0]

        self.serial_first = serial_first
        self.serial_second = serial_second
        self.serial_third = serial_third

        self.init_ros()
        self.find_arduino()
        # self.gpio_setup()
        self.gear_ratio = {
            "base": 120,
            "shoulder": 120,
            "elbow": 100,
            "wrist1": 100,
            "wrist2": 100
        }
        self.connected = False
        self.error_check_rate = rospy.Rate(1)
        self.last_joy_time = rospy.Time(0)
        self.joy_interval = rospy.Duration(0.1)
        self.axes = {}  # Dictionary to store ODrive axes
        self._connect_to_odrives()
        self.chain = ikpy.chain.Chain.from_urdf_file(URDF_PATH, active_links_mask=[False, True, True, True, False])

    def init_ros(self):
        rospy.init_node("arm", anonymous=True)
        # rospy.on_shutdown(self.on_shutdown)
        rospy.Subscriber("/joy", Joy, self.joy_callback)

    def find_arduino(self):
        global arduino_serial
        rospy.loginfo(f"Waiting for Arduino on {port}...")

        while not rospy.is_shutdown():
            if os.path.exists(port):
                try:
                    arduino_serial = serial.Serial(port=port, baudrate=baudrate)
                    arduino_serial.write(b'S\n')
                    rospy.loginfo(f"Successfully connected to Arduino on {port}")
                    return
                except serial.SerialException as e:
                    rospy.logwarn(f"Failed to connect to Arduino on {port}: {e}")
            else:
                rospy.logwarn(f"{port} not found. Retrying in 1 second...")
            time.sleep(1)

    # def gpio_setup(self):
    #     # Setup
    #     GPIO.setmode(GPIO.BOARD)
    #     GPIO.setup(EN, GPIO.OUT, initial=GPIO.LOW)
    #     GPIO.setup(PWML1, GPIO.OUT, initial=GPIO.LOW)
    #     GPIO.setup(PWML2, GPIO.OUT, initial=GPIO.LOW)

    def _connect_to_odrives(self):
        # Connects to all three ODrives and initializes their axes.
        # print("Finding first ODrive...")
        # self.odrv_first = odrive.find_any(serial_number=self.serial_first)
        # if not self.odrv_first:
        #     raise RuntimeError(f"ODrive with serial {self.serial_first} not found!")

        print("Finding second ODrive...")
        self.odrv_second = odrive.find_any(serial_number=self.serial_second)
        if not self.odrv_second or isinstance(self.odrv_second, EmptyInterface):
            rospy.logerr("ODrive2 connection failed or device is uninitialized.")
            return

        print("Finding third ODrive...")
        self.odrv_third = odrive.find_any(serial_number=self.serial_third)
        if not self.odrv_third or isinstance(self.odrv_third, EmptyInterface):
            rospy.logerr("ODrive3 connection failed or device is uninitialized.")
            return

        # Mapping ODrive axes
        self.axes = {
            # "base": self.odrv_first.axis0,
            "base": None,
            "shoulder": self.odrv_second.axis1,
            "elbow": self.odrv_second.axis0,
            "wrist1": self.odrv_third.axis1,
            # "wrist2": self.odrv_third.axis0
        }

        # Setup each motor
        for axis_name, axis in self.axes.items():
            if axis == None:
                continue
            while axis.current_state != 1 and axis.current_state != 8:
                time.sleep(1)
            self.setup_motor(axis, axis_name)

        print("ODrives connected. Dumping previous errors:")
        self.log_errors()

        self.connected = True
        # send_via_lora("ARM_CONNECTED")
        
    def setup_motor(self, axis, name):
        """Ensures the motor is calibrated and ready for movement."""
        if not axis.motor.config.pre_calibrated:
            print(f"Calibrating motor on {name}...")
            axis.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE
            while axis.current_state != AXIS_STATE_IDLE:
                time.sleep(1)  # Wait for calibration

            axis.motor.config.pre_calibrated = True

        # Ensure control mode is set to position control
        # axis.controller.config.control_mode = CONTROL_MODE_POSITION_CONTROL
        # axis.controller.config.input_filter_bandwidth = 4
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        print(f"Motor on {name} is ready.")

    def stop_motors(self):
        """Stops all motors safely."""
        for axis in self.axes.values():
            axis.requested_state = AXIS_STATE_IDLE
            axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        print("All motors stopped.")

    def move_to_idle(self):
        print("Moving to Idle position...")

        for axis_name, axis in self.axes.items():
            if axis_name == "wrist2":
                break
            axis.requested_state = AXIS_STATE_HOMING
            while axis.min_endstop.endstop_state == False:
                time.sleep(1)
                
    def reboot(self):
        """Reboots all ODrives and resets the initial positions."""
        self.connected = False
        print("Rebooting ODrives...")
        # try:
        #     self.odrv_first.reboot()
        # except:
        #     print('First ODrive rebooted')
        try:
            self.odrv_second.reboot()
        except:
            print('Second ODrive rebooted')
        try:
            self.odrv_third.reboot()
        except:
            print('Third ODrive rebooted')
        print("ODrives rebooted.")

    def log_errors(self):
        print("Dumping errors...")
        # dump_errors(self.odrv_first)
        dump_errors(self.odrv_second)
        dump_errors(self.odrv_third)

    def check_motor_errors(self):
        print("motor error checking")
        while self.connected:
            for axis in self.axes.values():
                if axis == None:
                    continue
                if axis.error != 0 or axis.motor.error != 0 or axis.encoder.error != 0:
                    # send_via_lora("ARM_ERROR")
                    self.log_errors()
                    self.reboot()
                    self._connect_to_odrives()
                    # self.move_to_idle()
                    # self._connect_to_odrives()
            time.sleep(1)

    def check_connected(self):
        try:
            assert self.odrv_second is not None and not isinstance(self.odrv_second, list) and not isinstance(self.odrv_second, EmptyInterface)
            assert self.odrv_third is not None and not isinstance(self.odrv_third, list) and not isinstance(self.odrv_third, EmptyInterface)

            # Check if ODrive responds
            assert self.odrv_second.vbus_voltage > 0, "ODrive X is not responding"
            assert self.odrv_third.vbus_voltage > 0, "ODrive YZ is not responding"

            # Ensure axes are available
            for axis_id, axis in self.axes.items():
                if axis_id == "base":
                    continue
                assert axis is not None, f"Axis {axis_id} is not available"

            return True  # ODrive is connected

        except Exception as e:
            print(f"ODrive connection check failed: {e}")
            return False  # ODrive is not connected


    def move_arm(self, position):
        x, y, z = position
        last_angle = {
            "base": 0,
            "shoulder": 0,
            "elbow": 0,
            "wrist1": 0,
            "wrist2": 0
        }
        for axis_name, axis in self.axes.items():
            if axis == None:
                continue
            last_angle[axis_name] = (axis.encoder.pos_estimate / self.gear_ratio[axis_name]) * 360

        self.angles = move(self.chain, x, y, z, 0.0, last_angle["shoulder"], last_angle["elbow"])
        if self.angles is None:
            print("Invalid movement detected.")
            return

        self.move_to_angle(self.angles)

    def move_to_angle(self, angles):
        """Moves the specified gearbox to the specified angle with safety checks."""
        # Define safe motion limits for each axis
        safety_limits = {
            "base": {"min": 0, "max": 270},  # Base rotation limits in degrees
            "shoulder": {"min": 0, "max": 230},    # Shoulder limits
            "elbow": {"min": 0, "max": 270}  # Elbow limits
        }

        validation_results = self.validate_angles(angles, safety_limits)

        if not any(validation_results):
            print("WARNING: All motions exceed safe limits! Movement aborted.")
            print(angles)
            return

        motor_turns = {}
        for i, (axis_name, angle) in enumerate(zip(["base", "shoulder", "elbow"], angles)):
            if validation_results[i] == 0:
                print(f"WARNING: {axis_name} angle {angle}° out of bounds. Skipping.")
                continue

            if axis_name == "base":
                continue
                
            motor_turns[axis_name] = (angle / 360) * self.gear_ratio[axis_name]
            self.axes[axis_name].controller.input_pos = motor_turns[axis_name]

        print(f"Moving to {[angles[i] if validation_results[i] else 'SKIPPED' for i in range(3)]}° ({motor_turns} motor turns)")
        
    def move_wrist_velocity(self, wrist_key, velocity):
        print(f"Setting {wrist_key} velocity to {velocity}")
        
        self.axes[wrist_key].controller.input_vel = velocity


    def validate_angles(self, angles, limits):
        """Validate that angles are within safe limits"""
        axes_names = ["base", "shoulder", "elbow"]
        outputs = [1, 1, 1]
        for i, angle in enumerate(angles):
            if i >= len(axes_names):
                break
                
            axis_name = axes_names[i]
            if angle < limits[axis_name]["min"] or angle > limits[axis_name]["max"]:
                outputs[i] = 0

        return outputs

    # def forward(self):
    #     GPIO.output(EN, GPIO.LOW)
    #     GPIO.output(PWML1, GPIO.LOW)
    #     GPIO.output(PWML2, GPIO.HIGH)
    #     print("Moving Forward")

    # def backward(self):
    #     GPIO.output(EN, GPIO.LOW)
    #     GPIO.output(PWML1, GPIO.HIGH)
    #     GPIO.output(PWML2, GPIO.LOW)
    #     print("Moving Backward")

    # def brake(self):
    #     GPIO.output(EN, GPIO.LOW)
    #     GPIO.output(PWML1, GPIO.HIGH)
    #     GPIO.output(PWML2, GPIO.HIGH)
    #     print("Motor Stopped")

    def write_to_arduino(self, data):
        global arduino_serial
        try:
            if arduino_serial and arduino_serial.is_open:
                arduino_serial.write(data)
            else:
                raise serial.SerialException("Serial port not open")
        except serial.SerialException as e:
            rospy.logerr(f"Serial write failed: {e}")
            try:
                arduino_serial.close()
            except:
                pass
            self.find_arduino()  # Try to reconnect
        except Exception as e:
            rospy.logerr(f"Unexpected error during serial write: {e}")

    def joy_callback(self, msg):
        connected = self.check_connected()
        if connected == False:
            self._connect_to_odrives()

        now = rospy.Time.now()
        if now - self.last_joy_time < self.joy_interval:
            return  # Skip this message
        
        self.last_joy_time = now

        scale = 0.03
        dx = msg.axes[0] * scale  # X movement
        dy = msg.axes[1] * scale  # Y movement
        dz = msg.axes[3] * scale  # Z movement

        velocity1 = msg.axes[5] * 2
        velocity2 = msg.axes[4] * 2

        # prev_position = self.current_position.copy()

        self.current_position[1] += dy
        self.current_position[2] += dz

        # if msg.buttons[0] == 1:
        #     self.write_to_arduino(b'F\n')
        # elif msg.buttons[1] == 1:
        #     self.write_to_arduino(b'B\n')
        # elif msg.buttons[0] == 0 and msg.buttons[1] == 0:
        #     self.write_to_arduino(b'S\n')

        if msg.buttons[0] == 1:
            print("Sending Open command")
            self.write_to_arduino(b'O\n')
        elif msg.buttons[1] == 1:
            print("Sending Close command") 
            self.write_to_arduino(b'C\n')

        print(f"dx = {dx} dy = {dy} dz = {dz} velocity1 = {velocity1} velocity2 = {velocity2}")
        print(f"current_position: {self.current_position}")
        self.move_wrist_velocity("wrist1", velocity1)
        self.move_arm(self.current_position)
        # self.move_wrist_velocity(2, velocity2)

    def spin(self):
        while not rospy.is_shutdown():
            # self.check_motor_errors()
            self.error_check_rate.sleep()

    # def on_shutdown(self):
    #     print("Shutting down, cleaning up GPIO...")
    #     GPIO.cleanup()
    
    # def object_avoidance(self):
    #     while self.running:
    #         prev_current = self.odrv_first.axis0.motor.I_bus
    #         time.sleep(1)
    #         current = self.odrv_first.axis0.motor.I_bus
    #         if abs(current - prev_current) > 1:
    #             self.stop_motors()

if __name__ == "__main__":
    # Replace with actual ODrive serial numbers
    controller = ArmController("316732753431", "316932493431", "316932743431")

    controller.spin()