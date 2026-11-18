
import rclpy
import math
import time
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String

#ObsAvoid class
class ObsAvoid(Node):
    def __init__(self):
        super().__init__('obstacle_avoid')

        #Robot's dimensions, speed, and safety parameters
        self.robot_length = 0.35
        self.robot_width = 0.38 #changed it cuz wheels stuck out 
        self.forward_speed = 0.2
        self.sideways_speed = 0.1
        self.rotation_speed = 0.3
        self.min_dist = 0.8
        self.safe_margin = 0.15
        self.wall_distance = 0.5
        self.wall_gain = 0.3
        self.sensor_timeout = 0.5

        #The Goal Position
        self.goal_x = 0.0
        self.goal_y = 8.0
        self.goal_tolerance = 0.25

        #The route
        #Note to me: I will test #I fixed them -maryam
        self.waypoints = [
            (4.0, 0.0),
            (4.0, 8.0),
            (0.0, 8.0),
        ]

        self.waypoint_index = 0
        self.waypoint_tolerance = 0.30

        #Sensor readings (read from Lidar and Ultrasonic)
        self.front = None
        self.right = None
        self.left = None

        #Odometry
        self.robot_x = None
        self.robot_y = None
        self.robot_yaw = None

        #Sensor timestamps
        self.last_update = {}

        #Navigation and obstacle avoidance
        self.state = "CHECK"
        self.avoid_direction = 0
        self.strafe_start = None
        self.pass_start = None
        self.strafe_distance = 0.35
        self.pass_distance = 1.8 #changed so it fully pass the obstical -maryam

        #Subscriptions
        #subscribe to Lidar sensor
        self.laser_scan = self.create_subscription(
            LaserScan, '/scan', self.laserscan_callback, 10
        )

        #subscribe to right sonar of the ultrasonic
        self.right_sonar = self.create_subscription(
            LaserScan, '/sonar_right', self.rightSonar_callback, 10
        )

        #subscribe to left sonar of the ultrasonic
        self.left_sonar = self.create_subscription(
            LaserScan, '/sonar_left', self.leftSonar_callback, 10
        )

        #subscribe to /odom
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        #Publishers
        #publishes to /cmd_vel
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        #publishes the navigation information as String to /obstacle_info
        self.pubInfo = self.create_publisher(String, '/obstacle_info', 10)

        #Timer
        self.timer = self.create_timer(0.1, self.timer_callback)

        #logger
        self.get_logger().info('Autonomous Navigation Node Started')

    #Setting up the sensors
    def get_min_distance(self, msg):

        valid_ranges = [
            r for r in msg.ranges
            if math.isfinite(r)
            and msg.range_min <= r <= msg.range_max
        ]

        if valid_ranges:
            return min(valid_ranges)

        if msg.ranges and all(
            math.isinf(r) and r > 0 for r in msg.ranges
        ):
            return msg.range_max

        return None

    def laserscan_callback(self, msg):
        self.front = self.get_min_distance(msg)
        self.last_update['front'] = time.monotonic()

    def rightSonar_callback(self, msg):
        self.right = self.get_min_distance(msg)
        self.last_update['right'] = time.monotonic()

    def leftSonar_callback(self, msg):
        self.left = self.get_min_distance(msg)
        self.last_update['left'] = time.monotonic()

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        self.robot_yaw = math.atan2(siny, cosy)
        self.last_update['odom'] = time.monotonic()

    #Safety
    def ReadySensors(self):
        now = time.monotonic()

        for sensor in ['front', 'right', 'left', 'odom']:
            if sensor not in self.last_update:
                return False

            if now - self.last_update[sensor] > self.sensor_timeout:
                return False

        return all(
            value is not None
            for value in [
                self.front,
                self.right,
                self.left,
                self.robot_x,
                self.robot_y,
                self.robot_yaw,
            ]
        )

    def stop_robot(self):
        self.pub.publish(Twist())

    #Position calculations
    def distance_to(self, x, y):
        return math.hypot(
            x - self.robot_x,
            y - self.robot_y
        )

    def angles(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def heading_error(self, target_x, target_y):
        wanted_yaw = math.atan2(
            target_y - self.robot_y,
            target_x - self.robot_x
        )
        return self.angles(wanted_yaw - self.robot_yaw)

    def distance_from(self, position):
        if position is None:
            return 0.0

        return math.hypot(
            self.robot_x - position[0],
            self.robot_y - position[1]
        )

    #Detecting the Goal
    def check_reaching_to_goal(self):
        return (
            self.distance_to(self.goal_x, self.goal_y)
            <= self.goal_tolerance
        )

    #Wall following
    def wall_following(self, cmd):
        correction = 0.0

        if self.left < self.wall_distance:
            correction = -self.wall_gain * (
                self.wall_distance - self.left
            )

        elif self.right < self.wall_distance:
            correction = self.wall_gain * (
                self.wall_distance - self.right
            )

        correction = max(
            -self.sideways_speed,
            min(self.sideways_speed, correction)
        )

        cmd.linear.y = correction
        return cmd

    #obstacles
    #To avoid the obstacles when it comes in the robot's way
    def obstacles_avoided(self):
        return (
            self.robot_width / 2.0
            + self.safe_margin
            + 0.10
        )

    def robot_direction(self):
        avoid_success = self.obstacles_avoided()

        right_avoid = self.right > avoid_success
        left_avoid = self.left > avoid_success

        if left_avoid and right_avoid:
            if self.left >= self.right:
                return 1
            else:
                return -1

        elif left_avoid:
            return 1

        elif right_avoid:
            return -1

        return 0

    def side_is_clear(self):
        avoid_success = self.obstacles_avoided()

        if self.avoid_direction == 1:
            return self.left > avoid_success

        if self.avoid_direction == -1:
            return self.right > avoid_success

        return False

    #Navigation Info
    def publish_info(self):
        msg = String()

        msg.data = (
            f'Front: {self.front} | '
            f'Right: {self.right} | '
            f'Left: {self.left} | '
            f'State: {self.state} | '
            f'Waypoint: {self.waypoint_index}'
        )

        self.pubInfo.publish(msg)

    #Autonomous Control
    def timer_callback(self):
        cmd = Twist()

        #Stop the robot if sensor data is unavailable
        if not self.ReadySensors():
            self.state = "WAITING"
            self.stop_robot()
            self.publish_info()
            return

        if self.state == "WAITING":
            self.state = "CHECK"

        #To keep it stopped
        if self.state == "BLOCKED":
            self.stop_robot()
            self.publish_info()
            return

        #Stop the robot at goal
        if self.check_reaching_to_goal():
            self.state = "GOAL"
            self.stop_robot()
            self.publish_info()
            return

        if self.state == "GOAL":
            self.stop_robot()
            self.publish_info()
            return

        #move sideways and past obstacles
        if self.state == "STRAFE":
            if not self.side_is_clear():
                self.state = "BLOCKED"

            elif (
                self.distance_from(self.strafe_start)
                >= self.strafe_distance
                and self.front >= self.min_dist
            ):
                self.state = "PASS"
                self.pass_start = (self.robot_x, self.robot_y)

            else:
                cmd.linear.y = (
                    self.avoid_direction * self.sideways_speed
                )

        elif self.state == "PASS":
            if self.front < 0.3:  #self.min_dist changed to 0.3 or add a func that gets distance
                self.state = "BLOCKED"

            elif (
                self.distance_from(self.pass_start)
                >= self.pass_distance
            ):
                self.state = "FOLLOW"

            else:
                cmd.linear.x = self.forward_speed
                cmd = self.wall_following(cmd)

        elif self.state == "CHECK":
            if self.front >= self.min_dist:
                self.state = "FOLLOW"

            else:
                self.avoid_direction = self.robot_direction()

                if self.avoid_direction == 0:
                    self.state = "BLOCKED"

                else:
                    self.strafe_start = (
                        self.robot_x,
                        self.robot_y
                    )
                    self.state = "STRAFE"

        else:
            if self.waypoint_index < len(self.waypoints):
                target_x, target_y = (
                    self.waypoints[self.waypoint_index]
                )

                if (
                    self.distance_to(target_x, target_y)
                    <= self.waypoint_tolerance
                ):
                    self.waypoint_index += 1

            if self.waypoint_index >= len(self.waypoints):
                if self.check_reaching_to_goal():
                    self.state = "GOAL"
                else:
                    self.state = "BLOCKED"

            else:
                target_x, target_y = (
                    self.waypoints[self.waypoint_index]
                )

                error = self.heading_error(target_x, target_y)

                if abs(error) > 0.15:
                    self.state = "TURN"

                    cmd.angular.z = max(
                        -self.rotation_speed,
                        min(self.rotation_speed, 0.8 * error)
                    )

                elif self.front < self.min_dist:
                    self.state = "CHECK"

                else:
                    self.state = "FOLLOW"
                    cmd.linear.x = self.forward_speed
                    cmd = self.wall_following(cmd)

        #publish movements and navigation info
        self.pub.publish(cmd)
        self.publish_info()

def main(args=None):
    rclpy.init(args=args)
    obj = ObsAvoid()

    try:
        rclpy.spin(obj)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            obj.stop_robot()
        obj.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()