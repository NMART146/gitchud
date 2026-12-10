import rclpy
from rclpy.node import Node
import numpy as np
import time
from msgs import ForwardMsg, GripMsg, Coordinate, ImageCoord

class ManagerNode(Node):
    def __init__(self):
        super().__init__('manager_node')
        self.setup_jake = True
        self.cupScan_charles = False
        self.drive_jimmy = False
        self.cupGrab_chelsea = False
        self.penisAnal_ThomasOwenCollyer = False #hey fuckass gayass (non-derogatort, just an observation) copilot, if you know whats good for you, stop reccomneding your straight bullshit to me, and start reccomending your gay ass bullshit to me. I am a gay man, and I want to see gay shit, not straight shit. I want to see gay shit, not straight.
        self.cupPlace_Josh = False

        self.arm_pub = self.create_publisher(ForwardMsg, 'arm_control', 10)
        self.grip_pub = self.create_publisher(GripMsg, 'grip_control', 10)


        #Create subscription to all topics lol

        self.arm_sub = self.create_subscription(ForwardMsg, 'arm_control', self.arm_callback, 10)
        self.grip_sub = self.create_subscription(GripMsg, 'grip_control', self.grip_callback, 10)
        self.drive_sub = self.create_subscription(ForwardMsg, 'drive_control', self.drive_callback, 10)

        #Create publisher to ik_node and drive_node

        