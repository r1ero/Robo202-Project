#imports
import math
import re
import time
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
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
    #read the quanternion four values from the /odom orientation
    x = orientation.x
    y = orientation.y
    z = orientation.z
    w = orientation.w

    #convert the quaternion orientation values into yaw (heading)
    sin_yaw = 2.0 * (w*z + x*y)
    cos_yaw = 1.0 - 2.0 * (y*y + z*z)
    yaw = math.atan2(sin_yaw, cos_yaw)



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
        self.create_subscription(Odemetry, ODOM_TOPIC, self.odom_callback, 10)
        self.create_subscription(LaserScan,SCAN_TOPIC,self.scan_callback,qos_profile_sensor_data)
        self.create_subscription(LaserScan, SONAR_LEFT_TOPIC, self.sonar_left_callback,qos_profile_sensor_data)
        self.create_subscription(LaserScan,SONAR_RIGHT_TOPIC, self.sonar_right_callback,qos_profile_sensor_data)
        self.create_subscription(String, OBSTACLE_INFO_TOPIC, self.obstacle_info_callback,10)

        #print latest info once every second
        self.create_timer(1.0, self.print_status)

    #callbacks
    def cmd_vel_callback(self, msg):
        self.cmd_vel = msg
    def odom_callback(self, msg):
        self.odom = msg
    def scan_callback(self, msg):
        self.scan = msg
    def sonar_left_callback(self, msg):
        self.sonar_left = msg
    def sonar_right_callback(self, msg):
        self.sonar_right = msg
    def obstacle_info_callback(self, msg):
        self.obstacle_info = msg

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
        if self.obstacle_info is None:
            return "waiting for data", "Wating for data"
        #get the text inside the ROS String message
        text = self.obstacle_info.data.lower()

        if "no obstacle" in text:
            obstacle_status = "Not detected"
        elif "obstacle detected" in text:
            obstacle_status = "Detected"
        else:
            obstacle_status = "Unknown"

        if "state:" in text:
            navigation_state = (
                text.split("State:",1)[1]
                .strip()
                .upper()
            )
        else:
            navigation_state = "Not found in message"
        return obstacle_status, navigation_state
    #gather latest values and print them together
    def print_status(self):
        lines = ["--- Robot Telemetry ---"]
        #display the movement command
        if self.cmd_vel is None:
            lines.append("Commanded velocity: waiting for data")
        else:
            lines.append(
                "Commanded velocity: "
                f"forward={self.cmd_vel.linear.x:.2f} m/s, "
                f"sideways={self.cmd_vel.linear.y:.2f} m/s, "
                f"angular={self.cmd_vel.angular.z:.2f} rad/s"
            )
        
        #display the robot position
        if self.odom is None:
            lines.append("Robot posotion and heading: waiting for data")
        else:
            position = self.odom.pose.pose.posotion
            orientation = self.odom.pose.pose.orientation
            yaw = get_yaw_from_quaternion(orientation)

            lines.append(
                "Robot position and heading: "
                f"x={position.x:.2f} m, "
                f"y={position.y:.2f} m, "
                f"heading={math.degrees(yaw):.1f} degrees"
            )
        #display the nearest valid reading from each sensor
        lines.append(f"Front Lidar: {self.format_distance(self.scan)}")
        lines.append(
            f"Left sensor: {self.format_distance(self.sonar_left)}"
        )
        lines.append(
            f"Right sensor: {self.format_distance(self.sonar_right)}"
        )

        #get and display obstacle information and the navigation state
        obstacle_status, navigation_state = (
            self.get_obstacle_status_and_state()
        )
        lines.append(f"Obstacle: {obstacle_status}")
        lines.append(f"Navigation state: {navigation_state}")
        #print the complete update
        self.get_logger().info("\n".join(lines))



def main(args=None):
    rclpy.init(args=args)
    node = PrintValueNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
        



