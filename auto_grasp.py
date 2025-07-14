#!/usr/bin/env python3
# coding=utf-8

"""
机械臂自动抓取系统
订阅底盘抓取对象信息，自动执行抓取任务
"""

import os
import sys
import json
import yaml
import time
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import String, Bool
from threading import Lock, Thread
import signal

# # 添加Alicia_duo_sdk到Python路径
# current_dir = os.path.dirname(os.path.abspath(__file__))
# sdk_path = os.path.abspath(os.path.join(current_dir, '..', 'Alicia_duo_sdk'))
# if sdk_path not in sys.path:
#     sys.path.insert(0, sdk_path)

from alicia_duo_sdk.controller import ArmController


class AutoGraspSystem(Node):
    def __init__(self):
        """初始化自动抓取系统"""
        super().__init__("auto_grasp_system")

        # 获取配置文件路径
        script_dir = os.path.dirname(os.path.abspath(__file__))
        self.workspace_config_path = os.path.join(
            script_dir, "config", "workspace_config.yaml"
        )
        self.grasp_config_path = os.path.join(
            script_dir, "config", "grasp_object_config.yaml"
        )

        # 加载配置
        self.load_configs()

        # 初始化机械臂控制器
        self.arm_controller = ArmController(debug_mode=False)

        # 抓取对象位置历史记录
        self.object_position_history = {}  # {object_name: [(position, timestamp), ...]}
        self.position_history_lock = Lock()

        # 当前可抓取对象字典（按配置文件中的顺序排序）
        self.graspable_objects = {}  # {object_name: position}
        self.graspable_objects_lock = Lock()

        # 底盘停止信号
        self.chassis_stop_signal = False
        self.chassis_stop_lock = Lock()

        # 系统状态
        self.is_grasping = False
        self.grasp_thread = None
        self.shutdown_flag = False

        # 设置QoS配置
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # ROS订阅者
        self.object_subscriber = self.create_subscription(
            String,
            "chassis/grasp_object",
            self.object_callback,
            qos_profile
        )

        self.chassis_stop_subscriber = self.create_subscription(
            Bool,
            "xuanya/graspable_chassis_stop",
            self.chassis_stop_callback,
            qos_profile,
        )

        # 连接机械臂
        if self.arm_controller.connect():
            self.get_logger().info("机械臂连接成功")
        else:
            self.get_logger().error("机械臂连接失败")
            sys.exit(1)

        # 启动抓取任务线程
        self.start_grasp_task()

        self.get_logger().info("自动抓取系统已启动")
        self.get_logger().info(f"监控对象: {self.grasp_objects}")
        self.get_logger().info(f"位置稳定时间要求: {self.position_stability_time}s")
        self.get_logger().info(f"时间戳超时阈值: {self.timestamp_timeout}s")

    def load_configs(self):
        """加载配置文件"""
        # 加载工作空间配置
        try:
            with open(self.workspace_config_path, "r", encoding="utf-8") as file:
                self.workspace_config = yaml.safe_load(file)
            self.get_logger().info(
                f"工作空间配置加载成功: {self.workspace_config_path}"
            )
        except Exception as e:
            self.get_logger().error(f"加载工作空间配置失败: {e}")
            sys.exit(1)

        # 加载抓取对象配置
        try:
            with open(self.grasp_config_path, "r", encoding="utf-8") as file:
                self.grasp_config = yaml.safe_load(file)

            self.grasp_objects = self.grasp_config.get(
                "grasp_objects", ["Red", "Orange", "Yellow", "Green", "Blue", "Purple"]
            )
            self.position_stability_time = self.grasp_config.get(
                "object_position_stability_required_time", 1.0
            )
            self.timestamp_timeout = self.grasp_config.get(
                "timestamp_timeout", 2.0
            )
            self.wait_chassis_stop_time = self.grasp_config.get(
                "wait_for_graspable_chassis_stop_time", 2.0
            )
            self.default_joint_rad = self.grasp_config.get(
                "default_joint_rad", [0, 0, 0, 0, 0, 0]
            )
            self.release_joint_rad = self.grasp_config.get(
                "release_joint_rad", [3.1401, -0.5522, -0.1519, -0.0107, 0.4633, 0.0031]
            )

            self.get_logger().info(f"抓取对象配置加载成功: {self.grasp_config_path}")
        except Exception as e:
            self.get_logger().error(f"加载抓取对象配置失败: {e}")
            sys.exit(1)

    def chassis_stop_callback(self, msg):
        """处理底盘停止信号"""
        with self.chassis_stop_lock:
            self.chassis_stop_signal = msg.data

        if msg.data:
            self.get_logger().info("收到底盘停止信号 (True) - 允许开始抓取")
        else:
            self.get_logger().debug("收到底盘停止信号 (False) - 暂停抓取")

    def object_callback(self, msg):
        """处理抓取对象消息"""
        try:
            # 解析JSON消息
            data = json.loads(msg.data)
            current_time = time.time()

            # 处理每个对象
            for obj_name, obj_data in data.items():
                if (
                    not isinstance(obj_data, dict)
                    or "position" not in obj_data
                    or "timestamp" not in obj_data
                ):
                    continue

                position = obj_data["position"]
                timestamp = obj_data["timestamp"]

                # 检查位置数据格式
                if not isinstance(position, list) or len(position) < 3:
                    continue

                # 检查时间戳是否超时
                time_diff = current_time - timestamp
                if time_diff > self.timestamp_timeout:
                    self.get_logger().debug(
                        f"对象 {obj_name} 时间戳过期: {time_diff:.3f}s > {self.timestamp_timeout}s"
                    )
                    # 从可抓取列表中移除过期对象
                    with self.graspable_objects_lock:
                        if obj_name in self.graspable_objects:
                            del self.graspable_objects[obj_name]
                    continue

                # 检查对象是否在监控列表中
                if obj_name not in self.grasp_objects:
                    continue

                # 更新位置历史
                self.update_position_history(obj_name, position[:3], timestamp)

                # 检查位置稳定性
                if self.is_position_stable(obj_name):
                    # 检查是否在工作空间内
                    if self.point_in_workspace(position[:3]):
                        # 更新可抓取对象列表
                        with self.graspable_objects_lock:
                            self.graspable_objects[obj_name] = position[:3]
                        self.get_logger().debug(
                            f"对象 {obj_name} 可抓取: {position[:3]}"
                        )
                    else:
                        # 移除不在工作空间的对象
                        with self.graspable_objects_lock:
                            if obj_name in self.graspable_objects:
                                del self.graspable_objects[obj_name]
                        self.get_logger().debug(f"对象 {obj_name} 不在工作空间内")
                else:
                    # 移除位置不稳定的对象
                    with self.graspable_objects_lock:
                        if obj_name in self.graspable_objects:
                            del self.graspable_objects[obj_name]
                    self.get_logger().debug(f"对象 {obj_name} 位置不稳定")

        except json.JSONDecodeError as e:
            self.get_logger().warn(f"JSON解析错误: {e}")
        except Exception as e:
            self.get_logger().error(f"处理对象消息时发生错误: {e}")

    def update_position_history(self, obj_name, position, timestamp):
        """更新对象位置历史"""
        with self.position_history_lock:
            if obj_name not in self.object_position_history:
                self.object_position_history[obj_name] = []

            # 添加新位置
            self.object_position_history[obj_name].append((position, timestamp))

            # 清理过期数据
            cutoff_time = (
                timestamp - self.position_stability_time - 0.5
            )  # 额外0.5秒缓冲
            self.object_position_history[obj_name] = [
                (pos, ts)
                for pos, ts in self.object_position_history[obj_name]
                if ts >= cutoff_time
            ]

    def is_position_stable(self, obj_name):
        """检查对象位置是否稳定"""
        with self.position_history_lock:
            if obj_name not in self.object_position_history:
                return False

            history = self.object_position_history[obj_name]
            if len(history) < 2:
                return False

            # 检查在要求时间内的位置变化
            latest_time = history[-1][1]
            stable_positions = [
                pos
                for pos, ts in history
                if latest_time - ts <= self.position_stability_time
            ]

            if len(stable_positions) < 2:
                return False

            # 计算位置变化
            latest_pos = np.array(stable_positions[-1])
            for pos in stable_positions[:-1]:
                distance = np.linalg.norm(np.array(pos) - latest_pos)
                if distance > 0.01:  # 变化超过1cm
                    return False

            return True

    def point_in_workspace(self, position):
        """检查点是否在工作空间内"""
        x, y, z = position

        # 计算极坐标
        polar_radius = np.sqrt(x**2 + y**2)
        angle = np.arctan2(y, x)

        # 检查每个高度区间
        for interval in self.workspace_config["workspace_height_intervals"]:
            height_range = interval["height_range"]
            max_polar_radius = interval["polar_radius"]
            angle_range = interval["angle_range"]

            # 检查高度范围
            if height_range[0] <= z <= height_range[1]:
                # 检查极坐标半径
                if polar_radius <= max_polar_radius:
                    # 检查角度范围
                    if angle_range[0] <= angle <= angle_range[1]:
                        return True

        return False

    def start_grasp_task(self):
        """启动抓取任务线程"""
        self.grasp_thread = Thread(target=self.grasp_task_loop, daemon=True)
        self.grasp_thread.start()
        self.get_logger().info("抓取任务线程已启动")

    def grasp_task_loop(self):
        """抓取任务主循环"""
        while not self.shutdown_flag:
            try:
                # 等待底盘停止信号
                with self.chassis_stop_lock:
                    if not self.chassis_stop_signal:
                        time.sleep(0.1)
                        continue

                # 底盘停止信号为True，等待self.wait_chassis_stop_time秒
                self.get_logger().info(f"底盘停止信号为True，等待{self.wait_chassis_stop_time}秒后开始抓取...")
                time.sleep(self.wait_chassis_stop_time)

                # 检查是否有可抓取对象
                with self.graspable_objects_lock:
                    if not self.graspable_objects:
                        time.sleep(0.1)
                        continue

                    # 按配置文件中的顺序排序
                    ordered_objects = []
                    for obj_name in self.grasp_objects:
                        if obj_name in self.graspable_objects:
                            ordered_objects.append(
                                (obj_name, self.graspable_objects[obj_name])
                            )

                    if not ordered_objects:
                        time.sleep(0.1)
                        continue

                # 开始抓取任务
                self.is_grasping = True

                for obj_name, obj_position in ordered_objects:
                    if self.shutdown_flag:
                        break

                    # 再次检查底盘停止信号
                    with self.chassis_stop_lock:
                        if not self.chassis_stop_signal:
                            self.get_logger().info("底盘停止信号变为False，停止抓取")
                            break

                    self.get_logger().info(
                        f"开始抓取对象: {obj_name} at {obj_position}"
                    )

                    if self.grasp_object(obj_name, obj_position):
                        self.get_logger().info(f"成功抓取对象: {obj_name}")

                        # 从可抓取列表中移除已抓取的对象
                        with self.graspable_objects_lock:
                            if obj_name in self.graspable_objects:
                                del self.graspable_objects[obj_name]
                    else:
                        self.get_logger().warn(f"抓取对象失败: {obj_name}")

                self.is_grasping = False

            except Exception as e:
                self.get_logger().error(f"抓取任务循环中发生错误: {e}")
                self.is_grasping = False
                time.sleep(1.0)

    def grasp_object(self, obj_name, obj_position):
        """执行单个对象的抓取"""
        try:
            # 1. 回到默认位姿
            self.get_logger().info("1. 回到默认位姿")
            if not self.move_to_default_pose():
                return False

            # 2. 进入预抓取姿态
            self.get_logger().info("2. 进入预抓取姿态")
            pre_grasp_position = [
                obj_position[0],
                obj_position[1],
                obj_position[2] + 0.1,
            ]
            if not self.move_to_grasp_pose(pre_grasp_position, is_pre_grasp=True):
                return False

            # 3. 进入抓取姿态
            self.get_logger().info("3. 进入抓取姿态")
            if not self.move_to_grasp_pose(obj_position, is_pre_grasp=False):
                return False

            # 4. 夹爪夹紧
            self.get_logger().info("4. 夹爪夹紧")
            self.arm_controller.set_gripper(
                100 * self.arm_controller.DEG_TO_RAD, wait_for_completion=True
            )
            time.sleep(1.0)

            # 5. 再次进入预抓取姿态
            self.get_logger().info("5. 再次进入预抓取姿态")
            if not self.move_to_grasp_pose(pre_grasp_position, is_pre_grasp=True):
                return False

            # 6. 回到默认位姿
            self.get_logger().info("6. 回到默认位姿")
            if not self.move_to_default_pose():
                return False

            # 7. 进入释放位姿
            self.get_logger().info("7. 进入释放位姿")
            if not self.move_to_release_pose():
                return False

            # 8. 夹爪松开
            self.get_logger().info("8. 夹爪松开")
            self.arm_controller.set_gripper(
                0 * self.arm_controller.DEG_TO_RAD, wait_for_completion=True
            )
            time.sleep(1.0)

            return True

        except Exception as e:
            self.get_logger().error(f"抓取过程中发生错误: {e}")
            return False

    def move_to_default_pose(self):
        """移动到默认位姿（逆序：joint6→joint5→...→joint0）"""
        try:
            current_angles = self.arm_controller.read_joint_angles()
            if current_angles is None:
                self.get_logger().error("无法读取当前关节角度")
                return False

            # 逆序移动关节
            for i in range(5, -1, -1):  # 从joint5到joint0
                target_angles = current_angles.copy()
                target_angles[i] = self.default_joint_rad[i]

                success = self.arm_controller.set_joint_angles(
                    target_angles, wait_for_completion=True, timeout=10.0
                )

                if not success:
                    self.get_logger().error(f"移动关节{i}到默认位置失败")
                    return False

                current_angles = target_angles
                time.sleep(0.5)

            return True

        except Exception as e:
            self.get_logger().error(f"移动到默认位姿时发生错误: {e}")
            return False

    def move_to_release_pose(self):
        """移动到释放位姿（逆序：joint6→joint5→...→joint0）"""
        try:
            current_angles = self.arm_controller.read_joint_angles()
            if current_angles is None:
                self.get_logger().error("无法读取当前关节角度")
                return False

            # 逆序移动关节
            for i in range(5, -1, -1):  # 从joint5到joint0
                target_angles = current_angles.copy()
                target_angles[i] = self.release_joint_rad[i]

                success = self.arm_controller.set_joint_angles(
                    target_angles, wait_for_completion=True, timeout=10.0
                )

                if not success:
                    self.get_logger().error(f"移动关节{i}到释放位置失败")
                    return False

                current_angles = target_angles
                time.sleep(0.5)

            return True

        except Exception as e:
            self.get_logger().error(f"移动到释放位姿时发生错误: {e}")
            return False

    def move_to_grasp_pose(self, target_position, is_pre_grasp=False):
        """移动到抓取姿态"""
        try:
            # 计算yaw角（从x轴正方向到目标点的角度）
            yaw = math.atan2(target_position[1], target_position[0])

            # 尝试不同的pitch角度，从90度开始降低
            for pitch_deg in range(90, -1, -10):  # 90°, 80°, 70°, ..., 0°
                pitch = math.radians(pitch_deg)
                roll = 0.0  # 翻滚角为0

                # 将欧拉角转换为四元数
                quaternion = self.euler_to_quaternion(roll, pitch, yaw)

                # 尝试逆运动学求解
                current_angles = self.arm_controller.read_joint_angles()
                if current_angles is None:
                    continue

                target_angles = self.arm_controller.inverse_kinematics_alicia_duo(
                    target_position, quaternion, current_angles
                )

                if target_angles is not None:
                    # 求解成功，执行运动
                    pose_type = "预抓取" if is_pre_grasp else "抓取"
                    self.get_logger().info(
                        f"进入{pose_type}姿态 - pitch: {pitch_deg}°, yaw: {math.degrees(yaw):.1f}°"
                    )

                    success = self.arm_controller.set_joint_angles(
                        target_angles, wait_for_completion=True, timeout=15.0
                    )

                    if success:
                        time.sleep(1.0)
                        return True
                    else:
                        self.get_logger().warn(f"执行运动失败，尝试下一个pitch角度")
                        continue
                else:
                    self.get_logger().debug(f"逆运动学求解失败 - pitch: {pitch_deg}°")

            self.get_logger().error("所有pitch角度都无法求解或执行")
            return False

        except Exception as e:
            self.get_logger().error(f"移动到抓取姿态时发生错误: {e}")
            return False

    def euler_to_quaternion(self, roll, pitch, yaw):
        """将欧拉角转换为四元数 [x, y, z, w]"""
        # 计算半角
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)

        # 计算四元数
        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy

        return [qx, qy, qz, qw]

    def shutdown_system(self):
        """关闭系统"""
        self.get_logger().info("正在关闭自动抓取系统...")

        self.shutdown_flag = True

        # 等待抓取任务完成
        if self.is_grasping:
            self.get_logger().info("等待当前抓取任务完成...")
            time.sleep(2.0)

        # 机械臂回到默认位置
        try:
            self.move_to_default_pose()
            self.arm_controller.set_gripper(0 * self.arm_controller.DEG_TO_RAD)
        except:
            pass

        # 断开机械臂连接
        self.arm_controller.disconnect()

        self.get_logger().info("自动抓取系统已关闭")


def main(args=None):
    """主函数"""
    rclpy.init(args=args)

    auto_grasp_system = None

    def signal_handler(signum, frame):
        """信号处理器"""
        print("\n接收到退出信号，正在安全关闭...")
        if auto_grasp_system:
            auto_grasp_system.shutdown_system()
        rclpy.shutdown()
        sys.exit(0)

    # 注册信号处理器
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        # 创建自动抓取系统
        auto_grasp_system = AutoGraspSystem()

        # 运行系统
        rclpy.spin(auto_grasp_system)

    except KeyboardInterrupt:
        print("程序被用户中断")
    except Exception as e:
        print(f"程序发生错误: {e}")
    finally:
        # 清理资源
        if auto_grasp_system:
            auto_grasp_system.shutdown_system()
            auto_grasp_system.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
