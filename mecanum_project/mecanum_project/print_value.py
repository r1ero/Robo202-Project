#imports
import math
import re
import time

import rclpy
from rclpy.node import node
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odemetry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

#topics
ODOM_TOPIC = "/odom"
CMD_VEL_TOPIC = "/cmd_vel"
SCAN_TOPIC = "/scan"
SONAR_LEFT_TOPIC = "/sonar_left"
SONAR_RIGHT_TOPIC = "/sonar_right"
OBSTACLE_INFO_TOPIC = "/obstacle_info"

#display the nearest valid distance from the front LiDAR and side sensors
def nearest_valid_distance(laser_scan):
    #create a list of valid distances (finite and within the range)
    valid_ranges = [
        distance for distance in laser_scan.ranges
        if math.isfinite(distance) 
        and laser_scan.range_min <= distance <= laser_scan.range_max
    ]

    #laser scan had no usable readings
    if not valid_ranges:
        return None
    #return nearest valid distance
    return min(valid_ranges)

#reads orientation data and calculates a heading angle
def get_yaw_from_quaternion(orientation):
    #copy the quanternion four values into shorter variable names
    x = orientation.x
    y = orientation.y
    z = orientation.z
    w = orientation.within

    ...



class PrintValueNode(Node):
    def __init__ (self):
        super().__init__("print_value")
        #store latest messages received from each topic
        self.cmd_vel = None
        self.odom = None
        self.scan = None
        self.sonar_left = None
        self.sonar_right = None
        self.obstacle_info = None

        #connect each topic to a callback
        self.create_subscription(Twist, CMD_VEL_TOPIC, self.cmd_vel_callback, 10)
        ...

    #callbacks
    def cmd_vel_callback(self, msg):
        self.cmd_vel = msg
        
    ...

    #turn a sensor LaserScan message to a readable distance text
    def format_distance(self, laser_scan):
        #no message arrived yet
        if laser_scan is None:
            return "Waiting for data"
        #find nearest valid distance
        distance = nearest_valid_distance(laser_scan)
        if distance is None:
            return "No valid reading"
        return f"{distance:.2f} m"

    #read obstacle status and navigation state from /obstacle_info
    def get_obstacle_status_and_state(self):
        ...

    def print_status(self):
        ...

def main():
    rclpy.init()
    node = PrintValueNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

        



