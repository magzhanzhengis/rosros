#!/usr/bin/env python3

import rospy
import asyncio
import websockets
import serial
import time

# Serial connection to Arduino
ARDUINO_PORT = "/dev/ttyARDUINOSCOOPING"  # Adjust if needed
BAUD_RATE = 9600

# Initialize ROS node
# rospy.init_node('scooping_control', anonymous=True)

try:
    arduino = serial.Serial(ARDUINO_PORT, BAUD_RATE, timeout=1)
    time.sleep(2)
    arduino.write(b"JETSON_READY\n")
    response = arduino.readline().decode('utf-8').strip()
    if response == "ARDUINO_READY":
        rospy.loginfo(f"Connected to Arduino on {ARDUINO_PORT}")
    else:
        rospy.logerr("Fail: Arduino didn't send correct response")
    print(arduino)
except Exception as e:
    rospy.logerr(f"Failed to connect to Arduino: {e}")
    arduino = None

# Command mapping for Arduino control
COMMANDS = {
    "MOVE_FORWARD_1": "U",    # Первый мотор вперёд
    "MOVE_BACKWARD_1": "D",   # Первый мотор назад
    "STOP_1": "S",            # Первый мотор стоп
    "MOVE_FORWARD_2": "V",    # Второй мотор вперёд
    "MOVE_BACKWARD_2": "B",   # Второй мотор назад
    "STOP_2": "N",            # Второй мотор стоп
}

async def websocket_handler(websocket, path):
    print("WebSocket connection established")
    try:
        async for message in websocket:
            print(f"Received WebSocket command: {message}")
            
            if arduino:
                # Handle speed commands (0-9)
                if message.startswith("SET_SPEED_"):
                    speed_value = message.split("_")[-1]
                    if speed_value.isdigit() and 0 <= int(speed_value) <= 9:
                        arduino.write(speed_value.encode())
                        print(f"Set speed: {speed_value}")
                    else:
                        print("Invalid speed command received")
                
                # Handle movement commands
                elif message in COMMANDS:
                    command_to_send = COMMANDS[message]
                    arduino.write(command_to_send.encode())
                    print(f"Sent command: {command_to_send}")
                
                else:
                    print(f"Unknown command: {message}")
    except Exception as e:
        print(f"WebSocket Error: {e}")

def start_websocket_server():
    start_server = websockets.serve(websocket_handler, "0.0.0.0", 8765)  # Listen on port 8765
    print("WebSocket server running on ws://0.0.0.0:8765")
    asyncio.get_event_loop().run_until_complete(start_server)
    asyncio.get_event_loop().run_forever()

if __name__ == "__main__":
    start_websocket_server()