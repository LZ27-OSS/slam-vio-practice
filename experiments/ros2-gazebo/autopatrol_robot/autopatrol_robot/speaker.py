import espeakng
import rclpy
from rclpy.node import Node

from autopatrol_interfaces.srv import SpeechText


class Speaker(Node):

    def __init__(self):
        super().__init__('speaker')

        self.speaker = espeakng.Speaker()
        self.speaker.voice = 'zh'

        self.service = self.create_service(
            SpeechText,
            'speaker',
            self.speech_callback,
        )

        self.get_logger().info('语音播报服务已启动：/speaker')

    def speech_callback(self, request, response):
        self.get_logger().info(f'正在朗读：{request.text}')

        try:
            self.speaker.say(request.text)
            self.speaker.wait()
            response.result = True
        except Exception as error:
            self.get_logger().error(f'语音播报失败：{error}')
            response.result = False

        return response


def main(args=None):
    rclpy.init(args=args)
    node = Speaker()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()