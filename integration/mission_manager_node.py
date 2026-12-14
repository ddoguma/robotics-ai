import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty
from std_srvs.srv import Trigger


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__('mission_manager')

        # 상태 정의: WAIT_ARRIVAL -> LOADING -> DONE (예외 시 STOP)
        self.state = 'WAIT_ARRIVAL'
        self.load_timeout_sec = 120.0
        self.load_timer = None

        # 구독 토픽
        self.create_subscription(Bool, '/mission/arrived', self.on_arrived, 10)
        self.create_subscription(Bool, '/mission/loaded', self.on_loaded, 10)

        # 발행 토픽 (Part B-1: /mission/load_start [std_msgs/Empty])
        self.load_start_pub = self.create_publisher(Empty, '/mission/load_start', 10)

        # 서비스 클라이언트 (Part A: /duckie/led/{green,blue,red} [std_srvs/Trigger])
        self.led_clients = {
            'green': self.create_client(Trigger, '/duckie/led/green'),
            'blue': self.create_client(Trigger, '/duckie/led/blue'),
            'red': self.create_client(Trigger, '/duckie/led/red'),
        }

        self.get_logger().info(f'[INIT] 상태: {self.state}')

        self.init_led_timer = self.create_timer(0.5, self.init_led)

    def init_led(self):
        if self.state != 'WAIT_ARRIVAL':
            self.init_led_timer.cancel()
            return

        if not self.led_clients['red'].service_is_ready():
            return

        self.init_led_timer.cancel()
        self.set_led('red')

    def set_led(self, color: str):
        client = self.led_clients.get(color)
        if client is None:
            self.get_logger().warn(f'[LED] 알 수 없는 색상 요청: "{color}"')
            return

        if not client.service_is_ready():
            self.get_logger().warn(f'[LED] /duckie/led/{color} 서비스 미준비 -> 호출 생략')
            return

        req = Trigger.Request()
        future = client.call_async(req)
        future.add_done_callback(
            lambda fut, c=color: self._on_led_response(fut, c)
        )
        self.get_logger().info(f'[LED] /duckie/led/{color} 서비스 호출 요청')

    def _on_led_response(self, future, color: str):
        try:
            resp = future.result()
            if resp.success:
                self.get_logger().info(f'[LED] "{color}" 변경 성공: {resp.message}')
            else:
                self.get_logger().warn(f'[LED] "{color}" 변경 실패 응답: {resp.message}')
        except Exception as exc:
            self.get_logger().error(f'[LED] "{color}" 서비스 호출 예외: {exc}')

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

        self.load_start_pub.publish(Empty())
        self.get_logger().info('[PUB] /mission/load_start (Empty) 발행')

        self.start_load_timeout()

    def on_loaded(self, msg: Bool):
        if self.state != 'LOADING':
            self.get_logger().warn(
                f'[IGNORED] 현재 상태({self.state})에서 /mission/loaded 수신됨 -> 무시'
            )
            return

        self.cancel_load_timeout()

        if not msg.data:
            self.get_logger().error('[ABORT] /mission/loaded=False 수신 -> STOP 전환')
            self.state = 'STOP'
            self.set_led('red')
            return

        self.get_logger().info('[EVENT] 적재 완료 신호(/mission/loaded=True) 수신 -> 미션 완료')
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
        print('[SHUTDOWN] mission_manager 종료')
    finally:
        node.cancel_load_timeout()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
