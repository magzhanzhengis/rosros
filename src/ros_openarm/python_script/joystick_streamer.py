#!/usr/bin/env python3

import asyncio
import websockets
import json

# Store active peer connections
pcs = set()

async def websocket_handler(websocket):
    """Handle WebSocket signaling."""
    print("Client connected")
    pcs.add(websocket)

    try:
        while True:
            joysignal = await websocket.recv()
            parsed_signal_json = json.loads(joysignal)  # First parse the JSON string
            print(f"Received message: {parsed_signal_json}")
            # store axes and buttons signals in axei = parsed_signal_json["axe/button"]
            # x = parsed_signal_json["x"]
            # y = parsed_signal_json["y"]

            # examples from GPT:
            #     if "arm_joystick" in data:
            #         joystick_data = data["arm_joystick"]
            #         print(f"Joystick position: x={joystick_data['x']}, y={joystick_data['y']}")
            #         # Process joystick data (e.g., control robotic arm)
            #         handle_joystick_control(joystick_data)

            #     elif "emergency_stop" in data:
            #         print("Emergency Stop triggered!")
            #         handle_emergency_stop()

    except Exception as e:
        print(f"WebSocket Error: {e}")
        #pcs.discard(websocket)

# example control handlers from GPT:
#     def handle_joystick_control(joystick_data):
#         """Handle the joystick control commands."""
#         # You can implement logic to control hardware or another system based on joystick position
#         x, y = joystick_data["x"], joystick_data["y"]
#         print(f"Controlling system with joystick: x={x}, y={y}")
#         # Example: send the joystick data to a robotic system to move it accordingly.

#     def handle_emergency_stop():
#         """Handle emergency stop signal."""
#         print("Emergency stop signal received! Stopping all operations.")
#         # Implement emergency stop functionality, e.g., stopping a robot or a motor.

async def cleanup():
    """Cleanup WebSocket connections on shutdown."""
    coros = [pcs.close() for pc in pcs]
    await asyncio.gather(*coros)
    pcs.clear()

async def main():
    print("WebSocket server running on ws://192.168.1.3:8080")
    async with websockets.serve(websocket_handler, "192.168.1.3", 8080):
        await asyncio.Future()

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("Shutting down...")