#!/usr/bin/env python3

import odrive
import time
from odrive.utils import dump_errors
from odrive.enums import AXIS_STATE_FULL_CALIBRATION_SEQUENCE, AXIS_STATE_CLOSED_LOOP_CONTROL, AXIS_STATE_IDLE, CONTROL_MODE_POSITION_CONTROL, INPUT_MODE_POS_FILTER, INPUT_MODE_TRAP_TRAJ
import serial 
import time
import csv
import pandas as pd
import rospy
import threading
from pynput import keyboard
from functools import partial
from std_msgs.msg import Char

from inverse_kin import move
# from lora import send_via_lora

ser = serial.Serial(port="/dev/ttyUSB1", baudrate=115200)

file_lock = threading.Lock()

IDLE_POSITION = 0.0

FIRST_TIMEOUT = 30  # Time before asking for idle
SECOND_TIMEOUT = 30   # Time before forcing idle

csv_file = "/home/jetson/catkin_ws/src/main/src/angles.csv"
csv_file_initial = "/home/jetson/catkin_ws/src/main/src/initial_position.csv"

# def initialize_csv():
#     try:
#         with open(csv_file, "r") as f:
#             lines = f.readlines()
#             if not lines or lines[0].strip() != "0,0,0,0":
#                 raise FileNotFoundError
#     except FileNotFoundError:
#         with open(csv_file, "w", newline="") as f:
#             writer = csv.writer(f)
#             writer.writerow([0.0, 0.0, 0.0, 0.0])  # First fixed row

def read_initial_positions():
    try:
        with open(csv_file_initial, "r") as f:
            lines = f.readlines()
            if lines:
                return [float(x) for x in lines[0].strip().split(",")]
    except FileNotFoundError:
        print("Initial positions file not found. Using default values.")

#function that write the values to the first row of the csv file always
def write_initial_positions(positions):
    with open(csv_file_initial, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(positions)

def update_csv(new_row):
    # Ensure file exists
    # initialize_csv()

    rows = []
    try:
        with open(csv_file, "r") as f:
            reader = list(csv.reader(f))
            if len(reader) > 1:  # Ignore first row
                rows = reader[1:]  # Keep everything except "0,0,0,0"
    except FileNotFoundError:
        pass

    # Append the new row
    rows.append(new_row)

    # Keep only the last three rows
    if len(rows) > 10:
        rows = rows[-10:]

    # Write back to file, ensuring the first row stays "0,0,0,0"
    with open(csv_file, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([0.0, 0.0, 0.0, 0.0])  # Always the first row
        writer.writerows(rows)  # Write last three values


class ArmController:
    def __init__(self, serial_first: str, serial_second: str, serial_third: str):
        # self.init_ros()
        self.serial_first = serial_first
        self.serial_second = serial_second
        self.serial_third = serial_third
        self.gear_ratio1 = 120  # 1 gearbox turn = 120 motor turns for two base motors 
        self.gear_ratio2 = 100  # 1 gearbox turn = 100 motor turns for other motors
        self.running = False
        self.initial_positions = read_initial_positions()
        self.axes = {}  # Dictionary to store ODrive axes
        self.current_axis = "X"  # Current axis being controlled
        # self._connect_to_odrives()
        # self.start_background_task()

    def init_ros(self):
        rospy.init_node("arm", anonymous=True)
        rospy.loginfo("ROS node initialized.")
        rospy.Subscriber("/wasd", Char, self.movement_callback)
		
    def connect_to_odrives(self):
        # """Connects to all three ODrives and initializes their axes."""
        # print("Finding first ODrive...")
        # self.odrv_first = odrive.find_any(serial_number=self.serial_first)
        # if not self.odrv_first:
        #     raise RuntimeError(f"ODrive with serial {self.serial_first} not found!")

        print("Finding second ODrive...")
        self.odrv_second = odrive.find_any(serial_number=self.serial_second)
        # if not self.odrv_second:
        #     raise RuntimeError(f"ODrive with serial {self.serial_second} not found!")

        print("Finding third ODrive...")
        self.odrv_third = odrive.find_any(serial_number=self.serial_third)
        # if not self.odrv_third:
        #     raise RuntimeError(f"ODrive with serial {self.serial_third} not found!")

        # Mapping ODrive axes
        self.axes = {
            # "X10": self.odrv_first.axis0,  # ODrive 1, Axis 0
            "X20": self.odrv_second.axis1,  # ODrive 2, Axis 0
            "X21": self.odrv_second.axis0,  # ODrive 2, Axis 1
            "X30": self.odrv_third.axis1   # ODrive 3, Axis 0
        }

        print("ODrives connected. Dumping previous errors:")
        # dump_errors(self.odrv_first, True)
        dump_errors(self.odrv_second, True)
        dump_errors(self.odrv_third, True)

        # Setup each motor
        for axis_name, axis in self.axes.items():
            while axis.current_state != 1 and axis.current_state != 8:
                time.sleep(1)
            self.setup_motor(axis, axis_name)

        self.initial_positions = read_initial_positions()
        # Ensure all motors are in idle mode

        self.running = True
        # send_via_lora("ARM_CONNECTED")
        

    def setup_motor(self, axis, name):
        """Ensures the motor is calibrated and ready for movement."""
        if not axis.motor.config.pre_calibrated:
            print(f"Calibrating motor on {name}...")
            axis.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE
            while axis.current_state != AXIS_STATE_IDLE:
                time.sleep(1)  # Wait for calibration

        # Ensure control mode is set to position control
        axis.controller.config.control_mode = CONTROL_MODE_POSITION_CONTROL
        axis.controller.config.input_mode = INPUT_MODE_TRAP_TRAJ
        axis.trap_traj.config.vel_limit = 10
        axis.trap_traj.config.accel_limit = 4
        axis.trap_traj.config.decel_limit = 4
        axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        print(f"Motor on {name} is ready.")

    def stop_motors(self):
        """Stops all motors safely."""
        for axis_name, axis in self.axes.items():
            axis.requested_state = AXIS_STATE_IDLE
            axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
        print("All motors stopped.")

    def move_to_idle(self):
        print("Moving to Idle position...")
        indx = 1
        for axis_name, axis in self.axes.items():
            axis.controller.input_pos = IDLE_POSITION - self.initial_positions[indx] + 0.5
            time.sleep(5)
            indx += 1
        
        indx = 1
        for axis_name, axis in self.axes.items():
            while abs(axis.encoder.pos_estimate - (IDLE_POSITION - self.initial_positions[indx] + 0.5)) > 0.1:
                time.sleep(1)  # Wait until position is reached

        for axis_name, axis in self.axes.items():
            axis.requested_state = AXIS_STATE_IDLE
        print("Motors is now in Idle mode.")

    def reboot(self):
        self.running = False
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

        df = pd.read_csv(csv_file)
        last_line = df.iloc[-1]
        self.initial_positions = last_line # !!! IT CAN BE A PROBLEM
        write_initial_positions(self.initial_positions)
        self.connect_to_odrives()

    def log_errors(self):
        print("Dumping errors...")
        # dump_errors(self.odrv_first)
        dump_errors(self.odrv_second)
        dump_errors(self.odrv_third)
        print("Errors dumped.")

    # def log_positions(self):
    #     while self.running:
    #         # print("Logging positions into csv file...")
    #         update_csv([0.0, round(self.axes["X20"].encoder.pos_estimate + self.initial_positions[1], 2), round(self.axes["X21"].encoder.pos_estimate + self.initial_positions[2], 2), round(self.axes["X30"].encoder.pos_estimate + self.initial_positions[3], 2)])
    #         # update_csv([round(self.axes["X10"].encoder.pos_estimate + self.initial_positions[0], 2), round(self.axes["X20"].encoder.pos_estimate + self.initial_positions[1], 2), round(self.axes["X21"].encoder.pos_estimate + self.initial_positions[2], 2), round(self.axes["X30"].encoder.pos_estimate + self.initial_positions[3], 2)])
    #         time.sleep(1)
    #         # prev_pos = axis.encoder.pos_estimate

    def check_motor_errors(self):
        while self.running:
            for axis_name, axis in self.axes.items():
                if axis.error != 0 or axis.motor.error != 0 or axis.encoder.error != 0:
                    # send_via_lora("ARM_ERROR")
                    self.running = False
                    self.log_errors()
                    self.reboot()
            time.sleep(0.5)
    
    # def object_avoidance(self):
    #     while self.running:
    #         prev_current = self.odrv_first.axis0.motor.I_bus
    #         time.sleep(1)
    #         current = self.odrv_first.axis0.motor.I_bus
    #         if abs(current - prev_current) > 1:
    #             self.stop_motors()

    # def start_background_task(self):
    #     """Start a background thread for writing last position"""
    #     threading.Thread(target=self.log_positions, daemon=True).start()
    #     threading.Thread(target=self.check_motor_errors, daemon=True).start()
    #     # threading.Thread(target=self.object_avoidance, daemon=True).start()

    def movement_callback(self, data):
        print(data.data)
        if chr(data.data) == 'f':
            self.stop_motors()
            self.move_to_idle()
            time.sleep(1)
            with open(csv_file, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow([0.0, 0.0, 0.0, 0.0])
            self.initial_positions = [0.0, 0.0, 0.0, 0.0]
            write_initial_positions(self.initial_positions)
            self.running = False
            self.reboot()
        elif chr(data.data) == 'o':
            self.running = True
            self.connect_to_odrives()
        elif chr(data.data) == 'r':
            self.reboot()
        elif chr(data.data) == 'g':
            print("Gripper Forward")
            ser.write(b'F')
        elif chr(data.data) == 'c':
            print("Gripper Backward")
            ser.write(b'B')
        elif chr(data.data) == 't':
            print("Gripper Stop")
            ser.write(b'S')
            # time.sleep(2)
        elif chr(data.data) == 'i':
            self.move_to_idle()
        elif chr(data.data) == 'x':
            self.move_arm("0.03/0/0")
        elif chr(data.data) == 'y':
            self.move_arm("0.0/0.03/0")
        elif chr(data.data) == 'z':
            self.move_arm("0.0/0/0.03")
        elif chr(data.data) == 'l':
            self.move_arm("0.0/-0.03/0.03")
        # elif data.data[0:3] == "ARM":
        #     print(data.data[3:])
        #     self.move_arm(data.data[3:])
            # positions = data.data.split("/")
            # df = pd.read_csv(csv_file)
            # last_line = df.iloc[-1]
            # last_angle = [(last_line[0]/120) * 360, (last_line[1]/120) * 360, (last_line[2]/100) * 360]
            # self.angles = move(float(positions[0]), float(positions[1]), float(positions[2]), last_angle)
            # self.move_to_angle(self.angles)

    def move_arm(self, data):
        if data == "1":
            self.move_writst('+')
        elif data == "-1":
            self.move_writst('-')
        else:
            positions = data.split("/")
            df = pd.read_csv(csv_file)
            last_line = df.iloc[-1]
            print(last_line)
            # last_angle = [(last_line[0]/120) * 360, (last_line[1]/120) * 360, (last_line[2]/100) * 360]
            last_angle = [(last_line.iloc[0] * 360) / 120, 
                (last_line.iloc[1] * 360) / 120, 
                (last_line.iloc[2] * 360) / 100]
            
            print(positions)
            print(last_angle)
            self.angles = move(float(positions[0]), float(positions[1]), float(positions[2]), last_angle[0], last_angle[1], last_angle[2])
            if self.angles is None:
                print("Invalid movement detected. Stopping motors...")
                # self.stop_motors()
                return
            print(self.angles)
            self.move_to_angle(self.angles)

    def move_to_angle(self, angles):
        """Moves the specified gearbox to the specified angle with safety checks."""
        # Define safe motion limits for each axis
        safety_limits = {
            "X10": {"min": -180, "max": 180},  # Base rotation limits in degrees
            "X20": {"min": 0, "max": 90},    # Shoulder limits
            "X21": {"min": 0, "max": 180},  # Elbow limits
            "X30": {"min": -100, "max": 100}   # Wrist limits
        }

        print(f"Moving to {angles}°")
        
        # Validate angles are within safe limits
        if not self.validate_angles(angles, safety_limits):
            print("WARNING: Motion exceeds safe limits! Movement aborted.")
            return False

        motor_turns1 = (angles[0] / 360) * self.gear_ratio1
        motor_turns2 = (angles[1] / 360) * self.gear_ratio1
        motor_turns3 = (angles[2] / 360) * self.gear_ratio2
        # motor_turns4 = (angles[3] / 360) * self.gear_ratio2

        print(f"Moving to {angles}° ({motor_turns1}, {motor_turns2}, {motor_turns3} motor turns)")

        motor_turns1 -= self.initial_positions[0]
        motor_turns2 -= self.initial_positions[1]
        motor_turns3 -= self.initial_positions[2]
        # motor_turns4 -= self.initial_positions[3]
        # self.axes["X10"].controller.input_pos = motor_turns1
        self.axes["X20"].controller.input_pos = motor_turns2
        self.axes["X21"].controller.input_pos = motor_turns3
        # self.axes["X30"].controller.input_pos = motor_turns4
        print(f"Moving to {angles}° ({motor_turns1}, {motor_turns2}, {motor_turns3} motor turns)")

        return True

    def move_writst(self, direction):
        print("Moving wrist...")
        if direction == "+":
            self.axes["X30"].controller.input_pos = self.axes["X30"].encoder.pos_estimate + 1
        elif direction == "-":
            self.axes["X30"].controller.input_pos = self.axes["X30"].encoder.pos_estimate - 1
        
        print(f"Moving wrist to {self.axes['X30'].encoder.pos_estimate}")

    def change_axis(self):
        """Switch between X, Y, and Z axes when 'H' is pressed"""
        axis_list = ["X", "Y", "Z", "W"]
        current_index = axis_list.index(self.current_axis)
        self.current_axis = axis_list[(current_index + 1) % len(axis_list)]
        print(f"Switched to {self.current_axis} axis")

    def validate_angles(self, angles, limits):
        """Validate that angles are within safe limits"""
        axes_names = ["X20", "X21"]
        for i, angle in enumerate(angles):
            if i >= len(axes_names):
                break
            
            if i == 0:
                continue  # Skip the base rotation for now
                
            axis_name = axes_names[i]
            if angle < limits[axis_name]["min"] or angle > limits[axis_name]["max"]:
                return False
        
        # Also validate that the resulting position won't cause collisions
        # This would require more complex collision detection logic based on your arm's geometry
        return True


# def on_press(key, controller):
#     try:
#         if key.char == "h":  # Change axis
#             print("Switching axis...")
#             controller.change_axis()
#             time.sleep(0.3)  # Prevent multiple rapid switches
#         elif key.char == "i":
#             print("Moving to idle position...")
#             controller.move_to_idle()
#         elif key.char == "r":
#             print("Rebooting ODrives...")
#             controller.reboot()
#         elif key.char == "s":
#             print("Stopping motors...")
#             controller.stop_motors()
#         elif key.char == "f":
#             print("Gripper Forward")
#             serial.write(b'F')
#         elif key.char == "b":
#             print("Gripper Backward")
#             serial.write(b'B')
#         elif key.char == "t":
#             serial.write(b'S')
#             time.sleep(2)
#             serial.write(b'I')
#             print("Gripper Stop")
#         elif key.char == "c":
#             print("connect")
#             controller._connect_to_odrives()
#         elif key.char == "w":
#             print("List up by z and y axis")
#             data = "0/-0.03/0.03"
#             controller.move_arm(data)
#             print(data)
#             time.sleep(0.1)
            
#     except AttributeError:
#         # Handle special keys
#         if key == keyboard.Key.up:  # Move up
#             print("Moving up...")
#             data = "0/0/0"
#             if controller.current_axis == "X":
#                 data = "0.03/0/0"
#             elif controller.current_axis == "Y":
#                 data = "0/0.03/0"
#             elif controller.current_axis == "Z":
#                 data = "0/0/0.03"
#             elif controller.current_axis == "W":
#                 data = "1"
#             controller.move_arm(data)
#             print(data)
#             time.sleep(0.1)

#         elif key == keyboard.Key.down:  # Move down
#             data = "0/0/0"
#             if controller.current_axis == "X":
#                 data = "-0.03/0/0"
#             elif controller.current_axis == "Y":
#                 data = "0/-0.03/0"
#             elif controller.current_axis == "Z":
#                 data = "0/0/-0.03"
#             elif controller.current_axis == "W":
#                 data = "-1"
#             controller.move_arm(data)
#             print("Moving down...")
#             print(data)
#             time.sleep(0.1)


if __name__ == "__main__":
    rospy.init_node("arm", anonymous=True)
    rospy.loginfo("ROS node initialized.")
    # Replace with actual ODrive serial numbers
    controller = ArmController("316732753431", "316932493431", "316932743431")

    rospy.Subscriber("/wasd", Char, controller.movement_callback)
    # Main ROS Loop (No Threading)
    rate = rospy.Rate(10)  # 10 Hz loop (adjust if needed)

    while not rospy.is_shutdown():
        if controller.running:
            try:
                update_csv([
                    0.0,
                    round(controller.axes["X20"].encoder.pos_estimate + controller.initial_positions[1], 2),
                    round(controller.axes["X21"].encoder.pos_estimate + controller.initial_positions[2], 2),
                    round(controller.axes["X30"].encoder.pos_estimate + controller.initial_positions[3], 2)
                ])
            except KeyError:
                rospy.logwarn("ODrive axes not initialized yet.")
        
        rate.sleep()  # Maintain loop timing

    # print("Arm control initialized.")
    # print("Controls:")
    # print("  Up/Down: Move in current axis")
    # print("  H: Switch between X, Y, Z axes")
    # print("  I: Move to idle position")
    # print("  R: Reboot ODrives")
    # print("  S: Stop motors")
    # print("  W: Wrist movement")
    # print("  F: Gripper Open")
    # print("  B: Gripper Close")
    # print("  T: Gripper Stop") 
    # print("  C: Connect to ODrives")     
    
    # try:
    #     # Setup the keyboard listener
    #     listener = keyboard.Listener(on_press=partial(on_press, controller=controller))
    #     listener.start()
        
    #     # Main loop to keep program running and handle other tasks
    #     while True:
    #         # This could include monitoring motor positions, temperatures, etc.
    #         time.sleep(0.1)
            
    # except KeyboardInterrupt:
    #     print("Stopping arm control...")
    #     # controller.stop_motors()

    # try:
    #     while True:
    #         if keyboard.is_pressed("h"):  # Change axis
    #             controller.change_axis()
    #             time.sleep(0.3)  # Prevent multiple rapid switches
            
    #         if keyboard.is_pressed("up"):  # Move up
    #             data = "0/0/0"
    #             if controller.current_axis == "X":
    #                 data = "0.5/0/0"
    #             elif controller.current_axis == "Y":
    #                 data = "0/0.5/0"
    #             elif controller.current_axis == "Z":
    #                 data = "0/0/0.5"
    #             controller.move_arm(data)
    #             time.sleep(0.1)  # Continuous control delay

    #         if keyboard.is_pressed("down"):  # Move down
    #             data = "0/0/0"
    #             if controller.current_axis == "X":
    #                 data = "-0.5/0/0"
    #             elif controller.current_axis == "Y":
    #                 data = "0/-0.5/0"
    #             elif controller.current_axis == "Z":
    #                 data = "0/0/-0.5"
    #             controller.move_arm(data)
    #             time.sleep(0.1)  # Continuous control delay

    #         if keyboard.is_pressed("i"):
    #             controller.move_to_idle()
            
    #         if keyboard.is_pressed("r"):
    #             controller.reboot()

    #         if keyboard.is_pressed("s"):
    #             controller.stop_motors()

    # except KeyboardInterrupt:
    #     print("Stopping arm control...")
