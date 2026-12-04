import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
 
 
class ObsAvoid(Node):
    def __init__(self):
        super().__init__("ObsAvoid")
 
        #speeds and distances 
        self.fwd_speed=0.2          # forward speed 
        self.strafe_speed=0.15      # sideways speed (linear.y)
        self.turn_speed=0.5         # rotation speed at corners
        self.min_dist=0.8           # obstacle threshold distance
        self.emergency_dist=0.3     # hard stop distance
        self.side_min=0.13          # smallest allowed sonar reading
        self.side_margin=0.15       # safety margin on the side
        self.max_strafe=0.9         # longest allowed sideways move
        self.pass_margin=0.15       # extra forward distance after the obstacle
        self.timeout=1.0            # data will be no outdated after this timeout
 
        #robot size (choosen by us)
        self.robot_length=0.35
        self.lidar_x=0.14         # lidar position in front of base_link
 
        #wall following 
        self.wall_target=0.79     # sonar reading when robot is centred
        self.follow_range=1.2     # ignore sonar readings farther than this
        self.wall_kp=0.6
        self.wall_max_vy=0.08
        self.heading_kp=2.0       # keeps the robot straight
        self.heading_max=0.3
 
        # THE COUNTER (incrementation method)
        self.obstacles_passed=0
        # obstacle order: Obs1, Obs3, Obs4, Obs5
        self.obs_length=[0.7, 0.8, 0.4, 0.6]       # size along the path
        self.strafe_dist=[0.5, 0.5, 0.5, 0.5]      # sideways distance
        self.strafe_side=[1, 1, 1, 1]              # 1 = left, -1 = right
        self.total_obstacles=len(self.obs_length)
        #corners: after this many obstacles passed, the next wall is a corner
        self.corner_after=[1, 3]
        self.corner_angle=[math.radians(90), math.radians(90)]
        self.corner_index=0
 
        #THE GOAL 
        self.goal_x=0.0
        self.goal_y=8.0
        self.goal_radius=0.4
 
        #sensor values 
        self.front=math.inf
        self.left=math.inf
        self.right=math.inf
        self.x=0.0
        self.y=0.0
        self.yaw=0.0
        self.scan_time=None
        self.left_time=None
        self.right_time=None
        self.odom_time=None
 
        #state
        self.state="FOLLOW"         # FOLLOW, CHECK, TURN, BLOCKED, GOAL
        self.phase=""               # STRAFE, PASS, RETURN, CORNER
        self.direction=0            # 1 = left, -1 = right
        self.start_x=0.0
        self.start_y=0.0
        self.start_time=self.get_clock().now()
        self.strafe_total=0.0
        self.stop_front=0.0
        self.heading=None
        self.corner_target=0.0
        self.old_state=""
 
        #subscribers, publishers and timer 
        self.laser_scan=self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.sonar_left=self.create_subscription(LaserScan, "/sonar_left", self.left_callback, 10)
        self.sonar_right=self.create_subscription(LaserScan, "/sonar_right", self.right_callback, 10)
        self.odom=self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.pub=self.create_publisher(Twist, "/cmd_vel", 10)
        self.info_pub=self.create_publisher(String, "/obstacle_info", 10)
        self.timer=self.create_timer(0.05, self.timer_callback)
 
        self.get_logger().info("ObsAvoid started")
 
 
    #callbacks 
    def scan_callback(self, msg):
        self.front=self.get_min(msg)
        self.scan_time=self.get_clock().now()
 
    def left_callback(self, msg):
        self.left=self.get_min(msg)
        self.left_time=self.get_clock().now()
 
    def right_callback(self, msg):
        self.right=self.get_min(msg)
        self.right_time=self.get_clock().now()
 
    def odom_callback(self, msg):
        self.x=msg.pose.pose.position.x
        self.y=msg.pose.pose.position.y
        q=msg.pose.pose.orientation
        self.yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.odom_time=self.get_clock().now()
 
 
    #functions 
    def get_min(self, msg):
        # nearest valid distance 
        nearest=math.inf
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                nearest=min(nearest, r)
        return nearest
    #to check if the data is outdated depending on timeout
    def is_fresh(self, t):    
        if t is None:
            return False
        age=(self.get_clock().now()-t).nanoseconds/1e9
        return age < self.timeout
 
    def data_ok(self):
        return (self.is_fresh(self.scan_time) and self.is_fresh(self.left_time)
                and self.is_fresh(self.right_time) and self.is_fresh(self.odom_time))
 
    def angle_error(self, target):
        return math.atan2(math.sin(target-self.yaw), math.cos(target-self.yaw))
 
    def keep_heading(self):
        #rotation command that keeps the robot straight
        if self.heading is None:
            return 0.0
        w=self.heading_kp*self.angle_error(self.heading)
        return max(-self.heading_max, min(self.heading_max, w))
 
    def mark_start(self):
        # to remember where this movement started (from /odom)
        self.start_x=self.x
        self.start_y=self.y
        self.start_time=self.get_clock().now()
 
    def moved(self):
        return math.hypot(self.x-self.start_x, self.y-self.start_y)
 
    def index(self):
        # the counter chooses which table entry to use
        return min(self.obstacles_passed, self.total_obstacles-1)
 
    def side_free(self, side):
        if side > 0:
            d=self.left
        else:
            d=self.right
        return d >= self.strafe_dist[self.index()]+self.side_margin
 
    def move(self, vx=0.0, vy=0.0, wz=0.0):
        msg=Twist()
        msg.linear.x=float(vx)
        msg.linear.y=float(vy)
        msg.angular.z=float(wz)
        self.pub.publish(msg)
 
    def publish_info(self):
        if self.front < self.min_dist:
            text="Obstacle detected"
        else:
            text="No obstacle"
        if math.isfinite(self.front):
            dist=f"{self.front:.2f} m"
        else:
            dist="inf"
        name=self.state
        if self.state == "TURN":
            if self.direction > 0:
                name="TURN_LEFT"
            else:
                name="TURN_RIGHT"
            if self.phase != "CORNER":
                name=name+f" ({self.phase})"
        msg=String()
        msg.data=(f"{text} | Front distance: {dist} | State: {name} | "
                  f"Passed: {self.obstacles_passed}/{self.total_obstacles}")
        self.info_pub.publish(msg)
 
 
    def timer_callback(self):
        self.publish_info()
 
        # log only when the state changes
        if self.state != self.old_state:
            self.get_logger().info(f"State: {self.state} | Passed: {self.obstacles_passed}/{self.total_obstacles}")
            self.old_state=self.state
 
        if self.state == "GOAL":
            self.move()
            return
 
        # remember the starting heading once odom is available
        if self.heading is None and self.odom_time is not None:
            self.heading=self.yaw
 
        # stop if any sensor data is missing or outdated
        if not self.data_ok():
            self.move()
            return
 
        if self.state == "BLOCKED":
            self.move()
            return
 
        # goal check: only after the counter says all obstacles are passed
        if self.state == "FOLLOW" and self.obstacles_passed >= self.total_obstacles:
            dist_goal=math.hypot(self.goal_x-self.x, self.goal_y-self.y)
            if dist_goal <= self.goal_radius:
                self.state="GOAL"
                self.move()
                self.get_logger().info("Goal reached. Stopping.")
                return
 
        if self.state == "FOLLOW":
            self.follow_wall()
        elif self.state == "CHECK":
            self.check_sides()
        elif self.state == "TURN":
            if self.phase == "STRAFE":
                self.strafe_away()
            elif self.phase == "PASS":
                self.pass_obstacle()
            elif self.phase == "RETURN":
                self.return_to_lane()
            elif self.phase == "CORNER":
                self.turn_corner()
 
 
    # FOLLOW: move forward and keep distance from the walls 
    def follow_wall(self):
        if self.front < self.emergency_dist:
            self.move()
            self.state="BLOCKED"
            return
 
        if self.front < self.min_dist:
            self.move()

            # NEW: all obstacles passed and a wall ahead = end of the course
            if self.obstacles_passed >= self.total_obstacles:
                self.state="GOAL"
                self.get_logger().info("Goal reached. Stopping.")
                return

            # is a corner due? the counter decides
            if (self.corner_index < len(self.corner_after)
                    and self.obstacles_passed >= self.corner_after[self.corner_index]):
                angle=self.corner_angle[self.corner_index]
                self.corner_index+=1
                if angle > 0:
                    self.direction=1
                else:
                    self.direction=-1
                self.heading=math.atan2(math.sin(self.heading+angle), math.cos(self.heading+angle))
                self.corner_target=self.heading
                self.state="TURN"
                self.phase="CORNER"
            else:
                self.state="CHECK"
                self.mark_start()
            return
 
        # small lateral correction using the side sensors
        vy=0.0
        left_ok=self.left < self.follow_range
        right_ok=self.right < self.follow_range
        if left_ok and right_ok:
            vy=self.wall_kp*(self.left-self.right)/2
        elif left_ok:
            vy=self.wall_kp*(self.left-self.wall_target)
        elif right_ok:
            vy=-self.wall_kp*(self.right-self.wall_target)
        vy=max(-self.wall_max_vy, min(self.wall_max_vy, vy))
        self.move(self.fwd_speed, vy, self.keep_heading())
 
 
    #CHECK: stopped, choose a side with enough clearance
    def check_sides(self):
        self.move()
        wait=(self.get_clock().now()-self.start_time).nanoseconds/1e9
        if wait < 0.8:
            return
        preferred=self.strafe_side[self.index()]
        if self.side_free(preferred):
            side=preferred
        elif self.side_free(-preferred):
            side=-preferred
        else:
            self.state="BLOCKED"
            self.get_logger().warn("Neither side has enough clearance. Blocked.")
            return
        self.direction=side
        self.stop_front=self.front          #to remember the obstacle distance
        self.strafe_total=0.0
        self.state="TURN"
        self.phase="STRAFE"
        self.mark_start()
 
 
    #STRAFE: move sideways using linear.y 
    def strafe_away(self):
        d=self.moved()    #how far the robot slid so far from odom
        if self.direction > 0:
            side_dist=self.left
        else:
            side_dist=self.right
 
        if d >= self.strafe_dist[self.index()]:
            self.move()
            self.strafe_total=d
            self.phase="PASS"
            self.mark_start()
        elif side_dist < self.side_min or d >= self.max_strafe:
            self.move()
            self.state="BLOCKED"
            self.get_logger().warn("No safe room to strafe. Blocked.")
        else:
            self.move(0.0, self.direction*self.strafe_speed, self.keep_heading())
 
 
    #PASS: drive past the obstacle, then add 1 to the counter 
    def pass_obstacle(self):
        if self.front < self.emergency_dist:
            self.move()
            self.state="BLOCKED"
            return
        # distance from robot centre to the end of the obstacle + half robot + margin
        need=(self.stop_front+self.lidar_x+self.obs_length[self.index()]
              +self.robot_length/2+self.pass_margin)
        if self.moved() >= need:
            self.obstacles_passed+=1        #increment 
            self.get_logger().info(f"Obstacle passed. Count = {self.obstacles_passed}/{self.total_obstacles}")
            self.phase="RETURN"
            self.mark_start()
            return
        self.move(self.fwd_speed, 0.0, self.keep_heading())
 
 
    #RETURN: strafe back to the middle of the corridor 
    def return_to_lane(self):
        back=-self.direction
        if back > 0:
            side_dist=self.left
        else:
            side_dist=self.right
        if self.moved() >= self.strafe_total or side_dist < self.side_min:
            self.move()
            self.state="FOLLOW"
            self.phase=""
            return
        self.move(0.0, back*self.strafe_speed, self.keep_heading())
 
 
    #CORNER: rotate in place using odom yaw 
    def turn_corner(self):
        error=self.angle_error(self.corner_target)
        if abs(error) < math.radians(2):
            self.move()
            self.state="FOLLOW"
            self.phase=""
            return
        w=max(-self.turn_speed, min(self.turn_speed, 2.0*error)) #w (omega) is the angular velocity controls how fast robot rotates
        if abs(w) < 0.1:
            if error > 0:
                w=0.1
            else:
                w=-0.1
        self.move(0.0, 0.0, w)
 
 
def main(args=None):
    rclpy.init(args=args)
    obj=ObsAvoid()
    try:
        rclpy.spin(obj)
    except KeyboardInterrupt:
        pass
    finally:
        obj.move()             
        obj.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
 
if __name__ == "__main__" :
    main()