import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__('mission_manager')

        # 상태 정의: WAIT_ARRIVAL -> LOADING -> DONE (예외 시 STOP)
        self.state = 'WAIT_ARRIVAL'
        self.load_timeout_sec = 20.0
        self.load_timer = None

        # 구독 토픽
        self.create_subscription(Bool, '/mission/arrived', self.on_arrived, 10)
        self.create_subscription(Bool, '/mission/loaded', self.on_loaded, 10)

        # 발행 토픽
        self.start_load_pub = self.create_publisher(Bool, '/mission/start_load', 10)
        self.led_pub = self.create_publisher(String, '/duckie/led_cmd', 10)

        self.get_logger().info(f'[INIT] 상태: {self.state}')

    def set_led(self, color: str):
        msg = String()
        msg.data = color
        self.led_pub.publish(msg)
        self.get_logger().info(f'[LED] 색상을 "{color}"로 변경 요청')

    def start_load_timeout(self):
        self.cancel_load_timeout()
        self.load_timer = self.create_timer(self.load_timeout_sec, self.on_load_timeout)

    def cancel_load_timeout(self):
        if self.load_timer is not None:
            self.load_timer.cancel()
            self.load_timer.destroy()
            self.load_timer = None

    def on_arrived(self, msg: Bool):
        if not msg.data:
            return

        if self.state != 'WAIT_ARRIVAL':
            self.get_logger().warn(
                f'[IGNORED] 현재 상태({self.state})에서 /mission/arrived 수신됨 -> 무시'
            )
            return

        self.get_logger().info('[EVENT] 도착 신호(/mission/arrived) 수신 -> 적재 단계 진입')
        self.state = 'LOADING'
        self.set_led('green')

        start_msg = Bool()
        start_msg.data = True
        self.start_load_pub.publish(start_msg)
        self.get_logger().info('[PUB] /mission/start_load 발행')

        self.start_load_timeout()

    def on_loaded(self, msg: Bool):
        if not msg.data:
            return

        if self.state != 'LOADING':
            self.get_logger().warn(
                f'[IGNORED] 현재 상태({self.state})에서 /mission/loaded 수신됨 -> 무시'
            )
            return

        self.cancel_load_timeout()
        self.get_logger().info('[EVENT] 적재 완료 신호(/mission/loaded) 수신 -> 미션 완료')
        self.state = 'DONE'
        self.set_led('blue')

    def on_load_timeout(self):
        self.cancel_load_timeout()
        if self.state == 'LOADING':
            self.get_logger().error(
                f'[TIMEOUT] {self.load_timeout_sec}초 내 적재 완료 미수신 -> STOP 전환'
            )
            self.state = 'STOP'
            self.set_led('red')


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('[SHUTDOWN] mission_manager 종료')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
