import math
import time
from pathlib import Path
from datetime import datetime

import cv2
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data

from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from nav2_simple_commander.robot_navigator import (
    BasicNavigator,
    TaskResult,
)

from autopatrol_interfaces.srv import SpeechText


class PatrolNode(BasicNavigator):

    def __init__(self):
        super().__init__('patrol_node')

        self.declare_parameter(
            'target_points',
            [0.03, 0.60, 1.274],
        )
        self.declare_parameter(
            'image_topic',
            '/camera_sensor/image_raw',
        )
        self.declare_parameter(
            'image_save_dir',
            str(Path.home() / 'patrol_images'),
        )

        self.image_dir = Path(
            self.get_parameter('image_save_dir').value
        ).expanduser()
        self.image_dir.mkdir(parents=True, exist_ok=True)

        self.bridge = CvBridge()
        self.latest_image = None

        self.image_subscription = self.create_subscription(
            Image,
            self.get_parameter('image_topic').value,
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.speaker_client = self.create_client(
            SpeechText,
            '/speaker',
        )

    def image_callback(self, msg):
        self.latest_image = msg

    def speak(self, text):
        if not self.speaker_client.wait_for_service(
            timeout_sec=3.0
        ):
            self.get_logger().warning('语音服务不可用')
            return False

        request = SpeechText.Request()
        request.text = text
        future = self.speaker_client.call_async(request)

        deadline = time.monotonic() + 30.0

        while rclpy.ok() and not future.done():
            if time.monotonic() >= deadline:
                future.cancel()
                self.get_logger().warning('语音服务响应超时')
                return False

            rclpy.spin_once(self, timeout_sec=0.1)

        if not future.done():
            return False

        try:
            response = future.result()
            if response is not None and response.result:
                self.get_logger().info(f'播报完成：{text}')
                return True

            self.get_logger().warning('语音服务返回失败')
        except Exception as error:
            self.get_logger().error(f'语音服务异常：{error}')

        return False

    def wait_for_localization(self):
        # BasicNavigator 已订阅 /amcl_pose。
        # 先接收已有定位，避免发布默认初始位置。
        self.get_logger().info('等待接收已有 AMCL 定位……')
        deadline = time.monotonic() + 30.0

        while rclpy.ok() and not self.initial_pose_received:
            if time.monotonic() >= deadline:
                self.get_logger().error(
                    '未收到 AMCL 定位。请检查 Nav2，'
                    '并在 RViz 中完成初始定位后重试。'
                )
                return False

            rclpy.spin_once(self, timeout_sec=0.1)

        if not rclpy.ok():
            return False

        self.get_logger().info('已接收定位，等待 Nav2 激活……')
        self.waitUntilNav2Active()
        return True

    def get_target_points(self):
        values = list(
            self.get_parameter('target_points').value
        )

        if not values or len(values) % 3 != 0:
            raise ValueError(
                'target_points 必须按 x、y、yaw 三个值一组填写'
            )

        if not all(math.isfinite(value) for value in values):
            raise ValueError('目标坐标必须是有限数值')

        return [
            values[index:index + 3]
            for index in range(0, len(values), 3)
        ]

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        return pose

    def navigate(self, x, y, yaw):
        if not self.goToPose(self.make_pose(x, y, yaw)):
            self.get_logger().error('导航目标被拒绝')
            return False

        deadline = time.monotonic() + 180.0
        next_log = 0.0

        while rclpy.ok():
            if self.isTaskComplete():
                break

            now = time.monotonic()

            if now >= deadline:
                self.get_logger().error('导航超时，取消任务')
                self.cancelTask()
                return False

            if now >= next_log:
                feedback = self.getFeedback()
                if feedback is not None:
                    remaining = Duration.from_msg(
                        feedback.estimated_time_remaining
                    ).nanoseconds / 1e9
                    self.get_logger().info(
                        f'预计剩余时间：{remaining:.1f} 秒'
                    )
                next_log = now + 2.0

        if not rclpy.ok():
            return False

        result = self.getResult()

        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('导航成功，已到达目标点')
            return True

        self.get_logger().error(f'导航未成功，结果：{result}')
        return False

    def record_image(self, point_number):
        # 丢弃之前缓存的图像，等待到点后收到的新一帧。
        self.latest_image = None
        deadline = time.monotonic() + 10.0

        while rclpy.ok() and self.latest_image is None:
            if time.monotonic() >= deadline:
                self.get_logger().error(
                    '等待图像超时，请检查相机话题'
                )
                return False

            rclpy.spin_once(self, timeout_sec=0.1)

        if self.latest_image is None:
            return False

        try:
            image = self.bridge.imgmsg_to_cv2(
                self.latest_image,
                desired_encoding='bgr8',
            )

            stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            path = self.image_dir / (
                f'point_{point_number}_{stamp}.jpg'
            )

            if not cv2.imwrite(str(path), image):
                raise RuntimeError('cv2.imwrite 返回 False')

            self.get_logger().info(f'照片已保存：{path}')
            return True

        except Exception as error:
            self.get_logger().error(f'保存照片失败：{error}')
            return False

    def run_patrol(self):
        points = self.get_target_points()

        if not self.wait_for_localization():
            return

        self.speak('开始执行巡检任务')

        for number, (x, y, yaw) in enumerate(points, start=1):
            self.speak(f'正在前往第{number}个巡检点')

            if not self.navigate(x, y, yaw):
                self.speak('导航未成功，停止本次巡检')
                return

            self.speak('已经到达目标点，准备记录图像')

            if not self.record_image(number):
                self.speak('图像记录失败，停止本次巡检')
                return

            self.speak('图像记录完成')

        self.speak('本次巡检任务完成')


def main(args=None):
    rclpy.init(args=args)
    patrol = None

    try:
        patrol = PatrolNode()
        patrol.run_patrol()
    except KeyboardInterrupt:
        pass
    except Exception as error:
        if patrol is not None:
            patrol.get_logger().error(f'巡检异常：{error}')
        else:
            raise
    finally:
        if patrol is not None:
            patrol.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()