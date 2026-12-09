
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import cv2
import numpy as np


class LineDetection(Node):

    def __init__(self):
        super().__init__('line_detection')

        self.bridge = CvBridge()

        self.subscription = self.create_subscription(
            Image,
            '/duckie/camera/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('Line Detection Ready!')

    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='bgr8'
        )

        height, width = frame.shape[:2]

        # 1. 영상 하단 40%를 관심 영역으로 설정
        roi_y = int(height * 0.6)
        roi = frame[roi_y:height, :]

        # 2. 흑백 영상 변환
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

        # 3. 검은색 라인 검출
        _, mask = cv2.threshold(
            gray, 70, 255, cv2.THRESH_BINARY_INV
        )

        # 4. 노이즈 제거
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(
            mask, cv2.MORPH_OPEN, kernel
        )

        # 5. 검출 영역 찾기
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        # 화면 중앙 표시
        center_x = width // 2

        cv2.line(
            frame,
            (center_x, roi_y),
            (center_x, height - 1),
            (255, 0, 0), 2
        )

        # 관심 영역 표시
        cv2.rectangle(
            frame,
            (0, roi_y),
            (width - 1, height - 1),
            (255, 255, 0), 2
        )

        detected = False

        if contours:
            largest = max(contours, key=cv2.contourArea)

            if cv2.contourArea(largest) > 100:
                moments = cv2.moments(largest)

                if moments['m00'] != 0:
                    cx = int(
                        moments['m10'] / moments['m00']
                    )
                    cy = int(
                        moments['m01'] / moments['m00']
                    )

                    error = cx - center_x
                    detected = True

                    # 라인 중심점 표시
                    cv2.circle(
                        frame,
                        (cx, cy + roi_y),
                        6, (0, 255, 0), -1
                    )

                    cv2.putText(
                        frame,
                        f'Error: {error}px',
                        (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 255, 0), 2
                    )

        if not detected:
            cv2.putText(
                frame,
                'LINE LOST',
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (0, 0, 255), 2
            )

        cv2.imshow('Duckiebot Camera', frame)
        cv2.imshow('Black Line Mask', mask)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = LineDetection()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

