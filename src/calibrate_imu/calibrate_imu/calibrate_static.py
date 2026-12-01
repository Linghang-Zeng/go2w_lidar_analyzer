"""
静态标定
适合分析录包数据
body系：+x前，+y左，+z上
原始imu系的朝向：body绕y约17.833度
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import math
from rclpy.time import Time
from rclpy.duration import Duration

class CalibImu(Node):
    """
    收集原始imu数据
    变换到body系
    求平均值
    z加10.30
    """
    def __init__(self):
        super().__init__('calibrate_static')

        self.declare_parameter('duration', 10)  # 收集时间，保底5秒
        self.declare_parameter('ang', 162.167)  # 夹角

        self.duration = self.get_parameter('duration').value
        self.ang = self.get_parameter('ang').value

        # 暂存列表
        self.acc_bias_x = []
        self.acc_bias_y = []
        self.acc_bias_z = []
        self.ang_bias_x = []
        self.ang_bias_y = []
        self.ang_bias_z = []



        self.start_time = None  # 记录开始的时间戳
        self.is_done = False  # 结束标志位

        self.count = 0

        # 订阅imu数据
        self.raw_imu = self.create_subscription(Imu, '/utlidar/imu', self.get_imu, 10)
        self.get_logger().info(f'Imu订阅节点已创建，即将收集imu原始数据，共计{self.duration}秒\n夹角为{self.ang}度')
        self.get_logger().info('等待第一帧数据')
        self.duration = Duration(seconds=self.get_parameter('duration').value).nanoseconds / 1e9
        self.ang = self.get_parameter('ang').value * math.pi / 180
        
    def get_imu(self, msg):
        """对每一帧imu做收集、变换、存储"""
        # 检查是不是到时间了
        if self.is_done:
            return

        current_time = self.get_clock().now().nanoseconds / 1e9  # 当前时间
        # 若self.start_time为None，表明这是第一帧，记录第一帧的时间
        if self.start_time == None:
            self.start_time = current_time
        
        # 收集
        acc_x = msg.linear_acceleration.x
        acc_y = msg.linear_acceleration.y
        acc_z = msg.linear_acceleration.z

        gyro_x = msg.angular_velocity.x
        gyro_y = msg.angular_velocity.y
        gyro_z = msg.angular_velocity.z

        # 存储
        self.acc_bias_x.append(acc_x*math.cos(self.ang) + acc_z*math.sin(self.ang))
        self.acc_bias_y.append(acc_y)
        self.acc_bias_z.append(-acc_x*math.sin(self.ang) + acc_z*math.cos(self.ang))
        # self.acc_bias_x.append(acc_z*math.sin(self.ang) - acc_x*math.cos(self.ang))
        # self.acc_bias_z.append(-1 * acc_z / math.cos(self.ang))

        self.ang_bias_x.append(gyro_x*math.cos(self.ang) + gyro_z*math.sin(self.ang))
        self.ang_bias_y.append(gyro_y)
        self.ang_bias_z.append(-gyro_x*math.sin(self.ang) + gyro_z*math.cos(self.ang))        
        # self.ang_bias_x.append(gyro_z*math.sin(self.ang) - gyro_x*math.cos(self.ang))
        # self.ang_bias_z.append(-1 * gyro_z / math.cos(self.ang))

        self.count += 1

        self.get_logger().info(f'接收到第{self.count}帧数据，耗时{current_time-self.start_time}')

        # 计算耗时，检查是否到时间了。到时间就计算偏差平均数
        if current_time-self.start_time >= self.duration:
            self.is_done = True
            if self.count:
                self.calculate_and_write()
            else:
                self.get_logger().warn('无imu数据')
            return

    def calculate_and_write(self):
        # 计算，并存入文件中
        calib = {}
        calib['bias_acc_x'] = sum(self.acc_bias_x) / self.count
        calib['bias_acc_y'] = sum(self.acc_bias_y) / self.count
        calib['bias_acc_z'] = sum(self.acc_bias_z) / self.count + 10.30
        calib['bias_ang_x'] = sum(self.ang_bias_x) / self.count
        calib['bias_ang_y'] = sum(self.ang_bias_y) / self.count
        calib['bias_ang_z'] = sum(self.ang_bias_z) / self.count

        bias_acc = [calib['bias_acc_x'], calib['bias_acc_y'], calib['bias_acc_z']]
        bias_ang = [calib['bias_ang_x'], calib['bias_ang_y'], calib['bias_ang_z']]

        self.get_logger().info(f'\n标定结果\n'
                               f'acc_bias: {bias_acc}\n'
                               f'ang_bias: {bias_ang}\n')
        self.get_logger().info('标定结束，终端ctrl+c退出')


def main(args=None):
    rclpy.init(args=args)
    node = CalibImu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn('人为主动取消标定')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
