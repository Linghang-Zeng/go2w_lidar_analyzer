"""
动态标定
适合实机分析数据
body系：+x前，+y左，+z上
原始imu系的朝向：body绕y约163.121809度

状态机：
未开始      NOT_STARTED                 0s                state:-1
静态过渡     STATIC_TRANSITION           2s                state:0
静态标定     STATIC_CALIB                12s               state:1
停车过渡     PARKING_TRANSITION          2s                state:2
左旋转过渡   LEFT_ROTATION_TRANSITION     2s   0.8rad/s     state:3
左旋转测定   LEFT_ROTATION_MEASUREMENT    12s  0.8rad/s     state:4
左旋转过渡   LEFT_ROTATION_TRANSITION     2s   0.8rad/s     state:5
停车过渡     PARKING_TRANSITION           2s                state:6
右旋转过渡   RIGHT_ROTATION_TRANSITION    2s   -0.8rad/s     state:7
右旋转测定   RIGHT_ROTATION_MEASUREMENT   12s  -0.8rad/s     state:8
右旋转过渡   RIGHT_ROTATION_TRANSITION    2s   -0.8rad/s     state:9
停车结束     PARKING_END                  2s                state:10
计算结果    CALC_RESULT                                    state:11
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import math
from rclpy.time import Time
from rclpy.duration import Duration
import os
import yaml
from geometry_msgs.msg import TwistStamped
from unitree_api.msg import Request  # 导入宇树go2w的运动api
import json


API_STOP = 1003  # 停车api_id
API_MOVE = 1008  # 运动api_id

class CalibImu(Node):
    def __init__(self):
        super().__init__('calibrate_sport')

        self.declare_parameter('static_duration', 12)  # 静态标定时间，默认12秒
        self.declare_parameter('rotation_duration', 12)  # 旋转标定时间，默认12秒
        self.declare_parameter('transition_duration', 2)  # 过渡时间，默认2秒
        self.declare_parameter('rotation_speed', 0.8)  # 旋转角速度，默认0.8rad/s
        self.declare_parameter('ang', 163.121809)  # 雷达绕y的安装角
        self.declare_parameter('acc_norm', 10.302)  # 加速度模长，默认10.302m/s^2

        self.static_duration = self.get_parameter('static_duration').value
        self.rotation_duration = self.get_parameter('rotation_duration').value
        self.transition_duration = self.get_parameter('transition_duration').value
        self.rotation_speed = self.get_parameter('rotation_speed').value
        self.ang = self.get_parameter('ang').value
        self.acc_norm = self.get_parameter('acc_norm').value

        self.state = -1  # 初始状态为-1，表示未开始
        self.start_time = None  # 记录开始的时间戳
        self.state_start_time = None  # 记录状态开始的时间戳

        self.static_acc = []  # 存储静态加速度数据
        self.static_gyro = []  # 存储静态陀螺仪数据
        self.left_gyro = []  # 存储左旋转陀螺仪数据
        self.right_gyro = []  # 存储右旋转陀螺仪数据

        self.timer = self.create_timer(0.02, self.tick)  # 定时器，每20ms调用一次tick函数

        self.raw_imu = self.create_subscription(Imu, '/utlidar/imu', self.calib, 10)
        self.unitree_sport = self.create_publisher(Request, '/api/sport/request', 10)

        self.get_logger().info(f'Imu订阅节点已创建，即将进行动态标定\n'
                               f'静态标定时间: {self.static_duration}s\n'
                               f'旋转标定时间: {self.rotation_duration}s\n'
                               f'过渡时间: {self.transition_duration}s\n'
                               f'旋转角速度: {self.rotation_speed}rad/s\n'
                               f'夹角为: {self.ang}度')
        self.get_logger().info('等待第一帧数据')

        self.static_duration = Duration(
            seconds=self.get_parameter('static_duration').value).nanoseconds / 1e9
        self.rotation_duration = Duration(
            seconds=self.get_parameter('rotation_duration').value).nanoseconds / 1e9
        self.transition_duration = Duration(
            seconds=self.get_parameter('transition_duration').value).nanoseconds / 1e9
        self.ang = self.get_parameter('ang').value * math.pi / 180  # 转换为弧度

    def next_state(self, now_time):
        self.state += 1
        self.state_start_time = now_time  # 更新当前状态的开始时间

    def tick(self):
        """定时器回调函数，根据当前状态执行相应操作"""
        if self.state == -1:
            # 发布停车命令
            self.publish_stop()
            return  # 未开始状态，不做任何处理

        now_time = self.get_clock().now().nanoseconds / 1e9
        elapse_time = now_time - self.state_start_time

        if self.state == 0:  # 静态过渡状态
            self.get_logger().info('静态过渡状态，等待2秒')
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_stop()
            if elapse_time >= self.transition_duration:
                self.next_state(now_time)
                self.get_logger().info('进入静态标定状态，开始收集数据')
        
        elif self.state == 1:  # 静态标定状态
            self.publish_stop()
            if elapse_time >= self.static_duration:
                self.next_state(now_time)
                self.get_logger().info('静态标定完成，进入停车过渡状态')

        elif self.state == 2:  # 停车过渡状态
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_stop()
            if elapse_time >= self.transition_duration:
                self.next_state(now_time)
                self.get_logger().info('停车过渡完成，等待下一步操作')

        elif self.state == 3:  # 左旋转过渡状态
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_move(self.rotation_speed)
            if elapse_time >= self.transition_duration:
                self.next_state(now_time)
                self.get_logger().info('左旋转过渡完成，进入左旋转测定状态')

        elif self.state == 4:  # 左旋转测定状态
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_move(self.rotation_speed)
            if elapse_time >= self.rotation_duration:
                self.next_state(now_time)
                self.get_logger().info('左旋转测定完成，进入左旋转过渡状态')

        elif self.state == 5:  # 左旋转过渡状态
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_move(self.rotation_speed)
            if elapse_time >= self.transition_duration:
                self.next_state(now_time)
                self.get_logger().info('左旋转过渡完成，进入停车过渡状态')

        elif self.state == 6:  # 停车过渡状态
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_stop()
            if elapse_time >= self.transition_duration:
                self.next_state(now_time)
                self.get_logger().info('停车过渡完成，进入右旋转过渡状态')

        elif self.state == 7:  # 右旋转过渡状态
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_move(-self.rotation_speed)
            if elapse_time >= self.transition_duration:
                self.next_state(now_time)
                self.get_logger().info('右旋转过渡完成，进入右旋转测定状态')

        elif self.state == 8:  # 右旋转测定状态
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_move(-self.rotation_speed)
            if elapse_time >= self.rotation_duration:
                self.next_state(now_time)
                self.get_logger().info('右旋转测定完成，进入右旋转过渡状态')

        elif self.state == 9:  # 右旋转过渡状态
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_move(-self.rotation_speed)
            if elapse_time >= self.transition_duration:
                self.next_state(now_time)
                self.get_logger().info('右旋转过渡完成，进入停车结束状态')

        elif self.state == 10:  # 停车结束状态
            self.get_logger().info(f"已耗时: {elapse_time:.2f}s")
            self.publish_stop()
            if elapse_time >= self.transition_duration:
                self.next_state(now_time)
                self.get_logger().info('停车结束，开始计算结果')

        elif self.state == 11:  # 计算结果状态
            self.publish_stop()
            self.get_logger().info('计算结果中...')
            self.calculate_results()
            self.get_logger().info('标定完成，程序结束')
            self.state = 12  # 标记为完成状态
            self.timer.cancel()  # 停止定时器
            self.get_logger().info('定时器已停止，程序结束，按Ctrl+C退出')

    def calib(self, msg):
        now_time = self.get_clock().now().nanoseconds / 1e9

        if self.state == -1:
            self.start_time = now_time  # 记下整个程序开始运行的时间
            self.state_start_time = now_time  # 更新当前状态的开始时间
            self.next_state(now_time)  # 跳转到下一个状态
            self.get_logger().info('开始静态标定，进入静态过渡状态')
            return

        if self.state not in [1, 4, 8]:  # 只有在静态标定状态和旋转测定状态才收集数据
            return  # 只有在静态标定状态下才收集数据

        acc_x = msg.linear_acceleration.x
        acc_y = msg.linear_acceleration.y
        acc_z = msg.linear_acceleration.z
        gyro_x = msg.angular_velocity.x
        gyro_y = msg.angular_velocity.y
        gyro_z = msg.angular_velocity.z

        # 变换到body系
        acc_body_x = acc_x * math.cos(self.ang) + acc_z * math.sin(self.ang)
        acc_body_y = acc_y
        acc_body_z = -acc_x * math.sin(self.ang) + acc_z * math.cos(self.ang)

        gyro_body_x = gyro_x * math.cos(self.ang) + gyro_z * math.sin(self.ang)
        gyro_body_y = gyro_y
        gyro_body_z = -gyro_x * math.sin(self.ang) + gyro_z * math.cos(self.ang)

        if self.state == 1:  # 静态标定状态
            self.static_acc.append((acc_body_x, acc_body_y, acc_body_z))
            self.static_gyro.append((gyro_body_x, gyro_body_y, gyro_body_z))
        elif self.state == 4:  # 左旋转测定状态
            self.left_gyro.append((gyro_body_x, gyro_body_y, gyro_body_z))
        elif self.state == 8:  # 右旋转测定状态
            self.right_gyro.append((gyro_body_x, gyro_body_y, gyro_body_z))
        
    def publish_move(self, vyaw):
        """发布旋转命令，vyaw为旋转角速度，单位rad/s"""
        req = Request()
        req.header.identity.api_id = API_MOVE
        req.parameter = json.dumps({
            "x": 0.0,
            "y": 0.0,
            "z": float(vyaw)
        })
        self.unitree_sport.publish(req)

    def publish_stop(self):
        """发布停车命令"""
        req = Request()
        req.header.identity.api_id = API_STOP
        req.parameter = ""
        self.unitree_sport.publish(req)

    def calculate_results(self):
        """计算标定结果"""
        if not self.static_acc or not self.static_gyro:
            self.get_logger().warn('未收集到静态数据，无法计算标定结果')
            return
        if not self.left_gyro or not self.right_gyro:
            self.get_logger().warn('未收集到旋转数据，无法计算标定结果')
            return

        def mean(data):
            return [sum(x) / len(x) for x in zip(*data)]

        def calib_p(ang_mean, ang_bias):
            """
            计算ang_z2x_proj和ang_z2y_proj
            param ang_mean: 旋转测定的陀螺仪均值
            param ang_bias: 静态标定的陀螺仪均值
            """
            ang_mean_positive = [mean - bias for mean, bias in zip(ang_mean, ang_bias)]
            positive_comp_x = ang_mean_positive[0] / ang_mean_positive[2]
            positive_comp_y = ang_mean_positive[1] / ang_mean_positive[2]
            return positive_comp_x, positive_comp_y


        self.get_logger().info('计算标定结果中...')

        static_acc_mean = mean(self.static_acc)
        static_acc_mean[2] += self.acc_norm  # 补偿加速度模长
        static_gyro_mean = mean(self.static_gyro)
        left_gyro_mean = mean(self.left_gyro)
        right_gyro_mean = mean(self.right_gyro)

        ang_z2x_proj_left, ang_z2y_proj_left = calib_p(left_gyro_mean, static_gyro_mean)
        ang_z2x_proj_right, ang_z2y_proj_right = calib_p(right_gyro_mean, static_gyro_mean)

        ang_z2x_proj = (ang_z2x_proj_left + ang_z2x_proj_right) / 2
        ang_z2y_proj = (ang_z2y_proj_left + ang_z2y_proj_right) / 2

        self.get_logger().info('检查ang_z2x_proj和ang_z2y_proj是否差值过大')
        proj_diff_z2x = abs(ang_z2x_proj_left - ang_z2x_proj_right)
        proj_diff_z2y = abs(ang_z2y_proj_left - ang_z2y_proj_right)
        self.get_logger().info(f'ang_z2x_proj_diff: {proj_diff_z2x}\n'
                               f'ang_z2y_proj_diff: {proj_diff_z2y}\n')
        if proj_diff_z2x > 0.1:
            self.get_logger().warn('ang_z2x_proj差值过大，可能存在异常数据，请检查旋转测定数据')
        else:
            self.get_logger().info('ang_z2x_proj差值正常')
        if proj_diff_z2y > 0.1:
            self.get_logger().warn('ang_z2y_proj差值过大，可能存在异常数据，请检查旋转测定数据')
        else:
            self.get_logger().info('ang_z2y_proj差值正常')


        self.get_logger().info('========= 标定结果 =========')

        self.get_logger().info(f'acc_static_bias: {static_acc_mean}')
        self.get_logger().info(f'gyro_static_bias: {static_gyro_mean}')
        self.get_logger().info(f'left_rotate_gyro_mean: {left_gyro_mean}')
        self.get_logger().info(f'right_rotate_gyro_mean: {right_gyro_mean}')
        self.get_logger().info(f'ang_z2x_proj: {ang_z2x_proj}')
        self.get_logger().info(f'ang_z2y_proj: {ang_z2y_proj}')

        self.get_logger().info('==========================')

def main(args=None):
    rclpy.init(args=args)
    node = CalibImu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.publish_stop()
        node.get_logger().info('程序被用户中断，停车，按Ctrl+C退出')
    except ZeroDivisionError as z:
        node.publish_stop()
        node.get_logger().info(f'{z}')
    finally:
        node.get_logger().info('程序结束，按Ctrl+C退出')
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
