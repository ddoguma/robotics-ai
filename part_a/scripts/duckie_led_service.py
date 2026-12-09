
import omni.usd
import omni.kit.app
import rclpy

from pxr import Gf
from rclpy.node import Node
from std_srvs.srv import Trigger

# 기존 서비스 정리
if "led_update_sub" in globals():
    led_update_sub = None

if "led_node" in globals():
    led_node.destroy_node()

# ROS 2 초기화
if not rclpy.ok():
    rclpy.init()


class LEDService(Node):

    def __init__(self):
        super().__init__("duckie_led_service")

        self.led_services = []

        for color in ["red", "green", "blue"]:
            service = self.create_service(
                Trigger,
                f"/duckie/led/{color}",
                self.make_callback(color)
            )
            self.led_services.append(service)

        print("Duckiebot LED Service Ready!")

    def make_callback(self, color):

        def callback(request, response):
            try:
                stage = omni.usd.get_context().get_stage()

                shader = stage.GetPrimAtPath(
                    "/World/Looks/LEDMaterial/Shader"
                )

                if not shader.IsValid():
                    raise RuntimeError("LED Shader not found")

                colors = {
                    "red": (1.0, 0.0, 0.0),
                    "green": (0.0, 1.0, 0.0),
                    "blue": (0.0, 0.0, 1.0)
                }

                rgb = Gf.Vec3f(*colors[color])

                shader.GetAttribute(
                    "inputs:diffuse_color_constant"
                ).Set(rgb)

                shader.GetAttribute(
                    "inputs:emissive_color"
                ).Set(rgb)

                response.success = True
                response.message = f"LED changed to {color}"

                print(response.message)

            except Exception as e:
                response.success = False
                response.message = str(e)

            return response

        return callback


led_node = LEDService()


def update_led(event):
    rclpy.spin_once(led_node, timeout_sec=0.0)


led_update_sub = (
    omni.kit.app.get_app()
    .get_update_event_stream()
    .create_subscription_to_pop(update_led)
)

