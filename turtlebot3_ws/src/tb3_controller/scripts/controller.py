#!/usr/bin/env python3

import rospy
import math
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion


class SiegwartController:

    def __init__(self):
        rospy.init_node('siegwart_controller', anonymous=False)

        # Goal pose
        self.x_goal = 2.0
        self.y_goal = 2.0
        self.theta_goal = 0.0

        # Controller gains
        self.k_rho = 0.4
        self.k_alpha = 0.8
        self.k_beta = -0.15

        # TurtleBot3 Burger limits
        self.v_max = 0.22
        self.w_max = 2.84

        # Goal tolerance
        self.rho_tol = 0.05

        # Current robot state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received = False

        # Subscriber: read current pose
        rospy.Subscriber('/odom', Odometry, self.odom_callback)

        # Publisher: send velocity command
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

        self.rate = rospy.Rate(10)

        rospy.loginfo('Controller started. Goal: (%.2f, %.2f)',
                      self.x_goal, self.y_goal)

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        _, _, self.yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

        self.odom_received = True

    def compute_errors(self):
        dx = self.x_goal - self.x
        dy = self.y_goal - self.y

        rho = math.sqrt(dx**2 + dy**2)
        phi = math.atan2(dy, dx)

        alpha = phi - self.yaw
        beta = self.theta_goal - phi

        # Normalize angles to (-pi, pi]
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        beta = math.atan2(math.sin(beta), math.cos(beta))

        return rho, alpha, beta

    def compute_control(self, rho, alpha, beta):
        v = self.k_rho * rho
        w = self.k_alpha * alpha + self.k_beta * beta

        # If the goal is behind the robot, reverse instead of making a large turn
        if abs(alpha) > math.pi / 2:
            v = -v

        return v, w

    def saturate(self, v, w):
        scale = min(
            1.0,
            self.v_max / (abs(v) + 1e-9),
            self.w_max / (abs(w) + 1e-9)
        )
        return scale * v, scale * w

    def stop(self):
        self.pub.publish(Twist())
        rospy.loginfo('Robot stopped.')

    def run(self):
        while not rospy.is_shutdown():

            if not self.odom_received:
                rospy.loginfo_throttle(1.0, 'Waiting for /odom...')
                self.rate.sleep()
                continue

            rho, alpha, beta = self.compute_errors()

            if rho < self.rho_tol:
                rospy.loginfo('Goal reached. rho = %.4f m', rho)
                self.stop()
                break

            v, w = self.compute_control(rho, alpha, beta)
            v, w = self.saturate(v, w)

            cmd = Twist()
            cmd.linear.x = v
            cmd.angular.z = w
            self.pub.publish(cmd)

            rospy.loginfo_throttle(
                1.0,
                'rho=%.3f alpha=%.3f beta=%.3f v=%.3f w=%.3f',
                rho, alpha, beta, v, w
            )

            self.rate.sleep()

        self.stop()


if __name__ == '__main__':
    try:
        node = SiegwartController()
        node.run()
    except rospy.ROSInterruptException:
        pass
