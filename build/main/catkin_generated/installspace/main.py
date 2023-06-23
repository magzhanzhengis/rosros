#!/usr/bin/env python2

import rospy
import json
import websocket

from sensor_msgs.msg import Image
from sensor_msgs.msg import Imu


from msgs.states import state
from enums.commands import COMMAND_TYPE

CAMERA_TOPIC   = '/csi_cam_0/image_raw'
IMU_TOPIC      = '/imu/data'
WEBSOCKET_ADDR = 'ws://34.88.182.215:9090/'

debug = True

class core:
    WSconnected = False
    server_ip   = '34.88.182.215'
    server_port = '9090'
    WS_url      = "ws://" + server_ip + ":" + server_port + '/'
    ws = None
    def __init__(self):
        rospy.init_node('core', anonymous=True)
        core.init_subscribers()
        core.websocket()

        rospy.spin()
    
    
    # # <-----------------Node parametres init------------------->
    # @staticmethod
    # def init_param():
    #     rospy.loginfo('[Core] reading initialization parameters')


    # <-----------------Websocket Connection------------------->
    @staticmethod
    def websocket():
        if(not core.WSconnected):
            WS_url = "ws://" + core.server_ip + ":" + core.server_port

            core.ws = websocket.WebSocketApp(WS_url,
                                on_message = core.on_message,
                                on_error = core.on_error,
                                on_close = core.on_close)
            
            core.ws.on_open = core.on_open
            core.ws.run_forever(ping_interval=13, ping_timeout=10)

    @staticmethod
    def on_open(ws):
        core.WSconnected = True
        rospy.loginfo('[Core] connected to websocket')
	

    @staticmethod
    def on_close(ws):
        core.WSconnected = False
        core.websocket()

    @staticmethod
    def on_message(ws, message):
        core.process_command(message)

    @staticmethod
    def on_error(ws, error):
        print('[Core] websocket error', error)

    
    # <-----------------Component callbacks------------------->
    @staticmethod
    def camera_callback(data):
        state.data = str(data.data)
        state.width = data.width
        state.height = data.height

    @staticmethod
    def imu_callback(data):
        state.avx = data.linear_acceleration.x
        state.avy = data.linear_acceleration.y
        state.avz = data.linear_acceleration.z

        state.qox = data.orientation.x
        state.qoy = data.orientation.y
        state.qoz = data.orientation.z
        state.qow = data.orientation.w

        state.avx = data.angular_velocity.x
        state.avy = data.angular_velocity.y
        state.avz = data.angular_velocity.z

    
    # <-----------------Subscribers------------------->
    @staticmethod
    def init_subscribers():
        rospy.Subscriber(CAMERA_TOPIC, Image, core.camera_callback)
        rospy.Subscriber(IMU_TOPIC, Imu, core.imu_callback)

    
    @staticmethod
    def process_command(cmd):
	print(cmd)
        cmd = json.loads(cmd)

	print(cmd['command'])
        msg = {'id': cmd['id']}
        if cmd['command'] == COMMAND_TYPE.COMMAND_MOVE:
            msg['response'] = 'success'
            core.ws.send(json.dumps(msg))
        elif cmd['command'] == COMMAND_TYPE.COMMAND_SHOW:

            # return all component states
            if cmd['target'] == COMMAND_TYPE.COMMAND_SHOW_TARGET_ALL:
                msg['response'] = state.__dict__
                core.ws.send(json.dumps(msg))

            elif cmd['target'] == COMMAND_TYPE.COMMAND_SHOW_TARGET_IMU:
                angular_velocity    = dict({'x': state.avx, 'y': state.avy, 'z': state.avz})
                linear_acceleration = dict({'x': state.lax, 'y': state.lay, 'z': state.laz})
                orientation         = dict({'x': state.qox, 'y': state.qoy, 'z': state.qoz, 'w': state.qow})

                msg['response'] = dict({'angular_velocity': angular_velocity, 'linear_acceleration': linear_acceleration, 'orientation': orientation})
                core.ws.send(json.dumps(msg))

            elif cmd['target'] == COMMAND_TYPE.COMMAND_SHOW_TARGET_CAMERA:
                data   = state.data
                width  = state.width
                height = state.height

                msg['response'] = {'data': data, 'width': width, 'height': height}
		print(msg['response'])
                core.ws.send(json.dumps(msg))
            else:
                msg['response'] = 'in developing'
                core.ws.send()

        

    


start = core()
print('asdads')
