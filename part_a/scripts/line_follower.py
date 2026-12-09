import time
import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from cv_bridge import CvBridge


class LineFollower(Node):

    def __init__(self):
        super().__init__('line_follower')

        self.bridge = CvBridge()

        self.base_speed = 0.05
        self.kp = 1.5
        self.max_angular = 1.0

        self.docked = False
        self.red_count = 0
        self.last_frame = time.monotonic()

        self.publisher = self.create_publisher(
            Twist, '/duckie/cmd_vel', 10
        )

        self.arrived_pub = self.create_publisher(
            Bool, '/mission/arrived', 10
        )

        self.subscription = self.create_subscription(
            Image,
            '/duckie/camera/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(
            0.1, self.watchdog
        )

        self.get_logger().info('Line Follower Ready!')

    def move(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.publisher.publish(msg)

    def stop(self):
        self.move(0.0, 0.0)

    def watchdog(self):
        if time.monotonic() - self.last_frame > 0.5:
            self.stop()

    def image_callback(self, msg):

        self.last_frame = time.monotonic()

        frame = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='bgr8'
        )

        height, width = frame.shape[:2]
        center_x = width // 2

        roi_y = int(height * 0.6)
        roi = frame[roi_y:height, :]

        # Black line detection
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

        _, mask = cv2.threshold(
            gray, 70, 255, cv2.THRESH_BINARY_INV
        )

        kernel = np.ones((3, 3), np.uint8)

        mask = cv2.morphologyEx(
            mask, cv2.MORPH_OPEN, kernel
        )

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        # Red stop line detection
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        red1 = cv2.inRange(
            hsv,
            np.array([0, 100, 70]),
            np.array([10, 255, 255])
        )

        red2 = cv2.inRange(
            hsv,
            np.array([170, 100, 70]),
            np.array([179, 255, 255])
        )

        red_mask = cv2.bitwise_or(red1, red2)

        red_ratio = (
            cv2.countNonZero(red_mask)
            / red_mask.size
        )

        if red_ratio > 0.08:
            self.red_count += 1
        else:
            self.red_count = 0

        if self.red_count >= 3:
            if not self.docked:
                self.docked = True
                self.get_logger().info(
                    'RED STOP LINE DETECTED'
                )
                arrived_msg = Bool()
                arrived_msg.data = True
                self.arrived_pub.publish(arrived_msg)

        status = 'LINE LOST'
        error = 0
        linear = 0.0
        angular = 0.0

        if self.docked:
            status = 'DOCKED'
            self.stop()

        elif contours:

            largest = max(
                contours, key=cv2.contourArea
            )

            if cv2.contourArea(largest) > 100:

                m = cv2.moments(largest)

                if m['m00'] != 0:

                    cx = int(m['m10'] / m['m00'])
                    cy = int(m['m01'] / m['m00'])

                    error = cx - center_x

                    normalized_error = (
                        error / (width / 2)
                    )

                    angular = float(np.clip(
                        -self.kp * normalized_error,
                        -self.max_angular,
                        self.max_angular
                    ))

                    linear = self.base_speed * (
                        1.0 - 0.5 *
                        abs(normalized_error)
                    )

                    self.move(linear, angular)

                    status = 'FOLLOWING'

                    cv2.circle(
                        frame,
                        (cx, cy + roi_y),
                        6, (0, 255, 0), -1
                    )

        if status == 'LINE LOST':
            self.stop()

        # Debug visualization
        cv2.rectangle(
            frame,
            (0, roi_y),
            (width - 1, height - 1),
            (255, 255, 0), 2
        )

        cv2.line(
            frame,
            (center_x, roi_y),
            (center_x, height - 1),
            (255, 0, 0), 2
        )

        color = (
            (0, 255, 0)
            if status == 'FOLLOWING'
            else (0, 0, 255)
        )

        lines = [
            f'State: {status}',
            f'Error: {error}px',
            f'V: {linear:.2f} W: {angular:.2f}',
            f'Red: {red_ratio:.3f}'
        ]

        for i, text in enumerate(lines):
            cv2.putText(
                frame, text,
                (10, 22 + i * 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5, color, 1
            )

        cv2.imshow('Duckiebot Autopilot', frame)
        cv2.imshow('Black Line Mask', mask)
        cv2.imshow('Red Stop Mask', red_mask)

        cv2.waitKey(1)


def main():
    rclpy.init()
    node = LineFollower()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            for _ in range(5):
                node.stop()
                time.sleep(0.05)

        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
