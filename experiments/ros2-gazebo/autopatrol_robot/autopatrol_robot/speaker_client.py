import sys

import rclpy
from rclpy.node import Node

from autopatrol_interfaces.srv import SpeechText


class SpeakerClient(Node):

    def __init__(self):
        super().__init__('speaker_client')

        self.client = self.create_client(
            SpeechText,
            'speaker'
        )

        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(
                'Waiting for speaker service...'
            )

    def send_request(self, text):
        request = SpeechText.Request()
        request.text = text
        return self.client.call_async(request)


def main(args=None):
    rclpy.init(args=args)

    node = SpeakerClient()

    text = (
        ' '.join(sys.argv[1:])
        if len(sys.argv) > 1
        else '默认语音文本'
    )

    future = node.send_request(text)

    rclpy.spin_until_future_complete(node, future)

    if future.result() is not None:
        node.get_logger().info(
            f'Service response: result={future.result().result}'
        )
    else:
        node.get_logger().error('Service call failed')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()