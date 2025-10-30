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

        # 话题超时监控
        self.last_object_message_time = 0.0
        self.object_message_timeout = 3.0  # 3秒超时
        self.last_object_message_lock = Lock()

        # 系统状态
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
            "camera/target_object",
            self.object_callback,
            qos_profile
        )

        self.chassis_stop_subscriber = self.create_subscription(
            Bool,
            "xuanya/graspable_chassis_stop",
            self.chassis_stop_callback,
            qos_profile,
        )

        # 创建定时器来监控话题超时
        self.timeout_timer = self.create_timer(
            0.5,  # 每0.5秒检查一次
            self.check_message_timeout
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
        self.get_logger().info(f"位置稳定容忍量: {self.object_position_stability_tolerance}m")
        self.get_logger().info(f"时间戳超时阈值: {self.timestamp_timeout}s")
        self.get_logger().info(f"话题消息超时阈值: {self.object_message_timeout}s")
        self.get_logger().info(f"相机位姿: {self.camera_position}, {self.camera_orientation}")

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
            self.object_position_stability_tolerance = self.grasp_config.get(
                "object_position_stability_tolerance", 0.01
            )
            self.timestamp_timeout = self.grasp_config.get(
                "timestamp_timeout", 2.0
            )
            self.pregrasp_height = self.grasp_config.get(
                "pregrasp_height", 0.1
            )
            self.wait_chassis_stop_time = self.grasp_config.get(
                "wait_for_graspable_chassis_stop_time", 2.0
            )
            self.default_joint_rad = self.grasp_config.get(
                "default_joint_rad", [0, 0, 0, 0, 0, 0]
            )
            self.release_joint_rad = self.grasp_config.get(
                "release_joint_rad", [3.14, 0, 0, 0, 0, 0]
            )

            # 加载相机位姿配置
            camera_pose = self.grasp_config.get("camera_pose", {})
            self.camera_position = np.array(camera_pose.get("position", [0.077, 0.0, 0.035]))
            self.camera_orientation = np.array(camera_pose.get("orientation", [0.0, 0.0, 0.0, 1.0]))

            # 保证夹爪末端抓取的偏移量
            self.gripper_offset = self.grasp_config.get("gripper_offset", [0.0, 0.0, 0.015])

            self.get_logger().info(f"抓取对象配置加载成功: {self.grasp_config_path}")
        except Exception as e:
            self.get_logger().error(f"加载抓取对象配置失败: {e}")
            sys.exit(1)

    def transform_camera_to_base(self, camera_position):
        """
        将相机坐标系下的位置转换为底盘坐标系下的位置
        
        Args:
            camera_position: 相机坐标系下的位置 [x, y, z]
            
        Returns:
            base_position: 底盘坐标系下的位置 [x, y, z]
        """
        try:
            # 将相机坐标转换为numpy数组
            camera_pos = np.array(camera_position[:3])
            
            # 使用四元数进行旋转变换
            rotated_pos = self.quaternion_rotate_point(camera_pos, self.camera_orientation)
            
            # 平移：先旋转，再平移
            base_position = rotated_pos + self.camera_position
            
            return base_position.tolist()
            
        except Exception as e:
            self.get_logger().error(f"坐标转换失败: {e}")
            return camera_position[:3]  # 转换失败时返回原坐标

    def quaternion_rotate_point(self, point, quaternion):
        """
        使用四元数旋转点
        
        Args:
            point: 3D点 [x, y, z]
            quaternion: 四元数 [x, y, z, w]
            
        Returns:
            rotated_point: 旋转后的3D点 [x, y, z]
        """
        # 四元数 [x, y, z, w]
        qx, qy, qz, qw = quaternion
        
        # 点坐标
        px, py, pz = point
        
        # 使用四元数旋转公式: v' = v + 2 * cross(q_vec, cross(q_vec, v) + q_w * v)
        # 其中 q_vec = [qx, qy, qz]
        
        # 计算 cross(q_vec, v)
        cross1_x = qy * pz - qz * py
        cross1_y = qz * px - qx * pz
        cross1_z = qx * py - qy * px
        
        # 计算 cross(q_vec, v) + q_w * v
        temp_x = cross1_x + qw * px
        temp_y = cross1_y + qw * py
        temp_z = cross1_z + qw * pz
        
        # 计算 cross(q_vec, temp)
        cross2_x = qy * temp_z - qz * temp_y
        cross2_y = qz * temp_x - qx * temp_z
        cross2_z = qx * temp_y - qy * temp_x
        
        # 最终结果: v' = v + 2 * cross2
        rotated_x = px + 2 * cross2_x
        rotated_y = py + 2 * cross2_y
        rotated_z = pz + 2 * cross2_z
        
        return np.array([rotated_x, rotated_y, rotated_z])

    def check_message_timeout(self):
        """检查话题消息是否超时"""
        try:
            current_time = time.time()
            
            with self.last_object_message_lock:
                # 如果从未收到过消息，不进行超时检查
                if self.last_object_message_time == 0.0:
                    return
                
                # 检查是否超时
                time_since_last_message = current_time - self.last_object_message_time
                
                if time_since_last_message > self.object_message_timeout:
                    # 清空可抓取对象字典
                    objects_cleared = False
                    with self.graspable_objects_lock:
                        if self.graspable_objects:
                            self.graspable_objects.clear()
                            objects_cleared = True
                    
                    if objects_cleared:
                        self.get_logger().info(
                            f"话题消息超时({time_since_last_message:.1f}s > {self.object_message_timeout}s)，"
                            "已清空可抓取对象字典"
                        )
                    
                    # 重置时间戳，避免重复日志
                    self.last_object_message_time = 0.0
                    
        except Exception as e:
            self.get_logger().error(f"检查消息超时时发生错误: {e}")

    def object_callback(self, msg):
        """处理抓取对象消息"""
        try:
            # 更新最后收到消息的时间
            current_time = time.time()
            with self.last_object_message_lock:
                self.last_object_message_time = current_time

            # 解析JSON消息
            data = json.loads(msg.data)
            
            # 检查是否为null（相机未识别到任何对象）
            if data is None:
                # self.get_logger().warn("相机未识别到任何对象")
                return

            # 处理每个对象
            for obj_name, obj_data in data.items():
                if (
                    not isinstance(obj_data, dict)
                    or "position" not in obj_data
                    or "timestamp" not in obj_data
                ):
                    continue

                camera_position = obj_data["position"]
                timestamp = obj_data["timestamp"]

                # 检查位置数据格式
                if not isinstance(camera_position, list) or len(camera_position) < 3:
                    continue

                # 将相机坐标转换为底盘坐标
                base_position = self.transform_camera_to_base(camera_position)
                # 添加夹爪偏移量
                base_position = (np.array(base_position) + np.array(self.gripper_offset)).tolist()

                # 检查时间戳是否超时
                time_diff = current_time - timestamp
                if time_diff > self.timestamp_timeout:
                    self.get_logger().info(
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

                # 更新位置历史（使用底盘坐标系位置）
                self.update_position_history(obj_name, base_position, timestamp)

                # 检查位置稳定性
                if self.is_position_stable(obj_name):
                    # 检查是否在工作空间内
                    if self.point_in_workspace(base_position):
                        # 更新可抓取对象列表
                        with self.graspable_objects_lock:
                            self.graspable_objects[obj_name] = base_position
                    else:
                        # 移除不在工作空间的对象
                        with self.graspable_objects_lock:
                            if obj_name in self.graspable_objects:
                                del self.graspable_objects[obj_name]
                        self.get_logger().info(f"对象 {obj_name} 不在工作空间内")
                else:
                    # 移除位置不稳定的对象
                    with self.graspable_objects_lock:
                        if obj_name in self.graspable_objects:
                            del self.graspable_objects[obj_name]
                    self.get_logger().info(f"对象 {obj_name} 位置不稳定")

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
        """检查对象位置是否稳定
        
        优化版本：平衡快速响应和稳定性判断
        - 时间窗口0.3秒，10Hz下可收集3-4个数据点
        - 至少需要2个点进行基本稳定性判断
        - 3个或更多点时进行更可靠的判断
        """
        with self.position_history_lock:
            if obj_name not in self.object_position_history:
                return False

            history = self.object_position_history[obj_name]
            if len(history) < 1:
                return False

            # 获取时间窗口内的所有位置
            # position_stability_time = 0.3秒（从配置文件加载）
            latest_time = history[-1][1]
            stable_positions = [
                pos
                for pos, ts in history
                if latest_time - ts <= self.position_stability_time
            ]

            # 需要至少2个数据点进行稳定性判断
            if len(stable_positions) < 2:
                self.get_logger().debug(
                    f"对象 {obj_name} 只有{len(stable_positions)}个位置点，需要至少2个点"
                )
                return False

            # 计算所有点的位置变化
            latest_pos = np.array(stable_positions[-1])
            max_distance = 0
            
            # 检查所有历史点与最新点的距离
            for pos in stable_positions[:-1]:
                distance = np.linalg.norm(np.array(pos) - latest_pos)
                max_distance = max(max_distance, distance)
                
                if distance > self.object_position_stability_tolerance:
                    self.get_logger().debug(
                        f"对象 {obj_name} 位置变化 {distance:.3f}m > 容差 {self.object_position_stability_tolerance}m，不稳定"
                    )
                    return False
            
            # 额外检查：如果有3个或更多点，验证趋势稳定性
            if len(stable_positions) >= 3:
                # 计算位置的标准差，确保没有振荡
                positions_array = np.array([stable_positions])
                std_dev = np.std(positions_array, axis=0).max()
                
                if std_dev > self.object_position_stability_tolerance * 0.5:
                    self.get_logger().debug(
                        f"对象 {obj_name} 位置标准差 {std_dev:.3f}m 过大，可能在振荡"
                    )
                    return False

            self.get_logger().debug(
                f"对象 {obj_name} 在{len(stable_positions)}个点内最大变化 {max_distance:.3f}m，判定为稳定"
            )
            return True

    def point_in_workspace(self, position):
        """检查点是否在工作空间内"""
        x, y, z = position

        # 首先检查软限制
        if not self.check_soft_limits(position):
            return False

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

    def check_soft_limits(self, position):
        """检查位置是否满足软限制要求"""
        x, y, z = position
        
        try:
            soft_limits = self.workspace_config.get("soft_limits", {})
            
            # 检查球形禁止区域
            sphere_exclusion = soft_limits.get("sphere_exclusion", {})
            if sphere_exclusion.get("enabled", False):
                center = sphere_exclusion.get("center", [0.0, 0.0, 0.0])
                radius = sphere_exclusion.get("radius", 0.2)
                
                # 计算到球心的距离
                distance = np.sqrt((x - center[0])**2 + (y - center[1])**2 + (z - center[2])**2)
                if distance < radius:
                    self.get_logger().debug(f"位置 {position} 在球形禁止区域内")
                    return False
            
            # 检查矩形禁止区域
            rectangular_exclusion = soft_limits.get("rectangular_exclusion", {})
            if rectangular_exclusion.get("enabled", False):
                bounds = rectangular_exclusion.get("bounds", {})
                x_range = bounds.get("x_range", [-0.1, 0.1])
                y_range = bounds.get("y_range", [-0.1, 0.1])
                z_range = bounds.get("z_range", [-0.1, 0.1])
                
                if (x_range[0] <= x <= x_range[1] and 
                    y_range[0] <= y <= y_range[1] and 
                    z_range[0] <= z <= z_range[1]):
                    self.get_logger().debug(f"位置 {position} 在矩形禁止区域内")
                    return False
            
            return True
            
        except Exception as e:
            self.get_logger().warn(f"检查软限制时发生错误: {e}")
            return False  # 如果检查失败，默认失败

    def start_grasp_task(self):
        """启动抓取任务线程"""
        self.grasp_thread = Thread(target=self.grasp_task_loop, daemon=True)
        self.grasp_thread.start()
        self.get_logger().info("抓取任务线程已启动")

    def grasp_task_loop(self):
        """抓取任务主循环
        
        优化版本：减少循环延迟，提高响应速度
        - 减少sleep时间从50ms到10ms
        - 在等待底盘停止信号期间预先检查可抓取对象
        """
        while not self.shutdown_flag:
            try:
                # 优化：预先检查是否有可抓取对象（不等待底盘信号）
                target_obj_name = None
                target_obj_position = None
                
                with self.graspable_objects_lock:
                    # 按配置文件中的顺序找到第一个可抓取的对象
                    for obj_name in self.grasp_objects:
                        if obj_name in self.graspable_objects:
                            target_obj_name = obj_name
                            target_obj_position = self.graspable_objects[obj_name]
                            break
                
                # 如果没有可抓取对象，快速循环
                if target_obj_name is None:
                    time.sleep(0.01)  # 优化：从50ms减少到10ms
                    continue
                
                # 等待底盘停止信号
                with self.chassis_stop_lock:
                    if not self.chassis_stop_signal:
                        self.get_logger().debug("等待底盘停止信号...")
                        time.sleep(0.01)  # 优化：从50ms减少到10ms
                        continue

                # 底盘停止信号为True，等待配置的时间
                # 此时间已在配置文件中优化为0.1秒
                self.get_logger().info(
                    f"底盘停止信号为True，等待{self.wait_chassis_stop_time}秒后开始抓取..."
                )
                time.sleep(self.wait_chassis_stop_time)

                # 再次确认对象仍然可抓取（防止在等待期间对象移动）
                with self.graspable_objects_lock:
                    if target_obj_name not in self.graspable_objects:
                        self.get_logger().info(f"对象 {target_obj_name} 已不再可抓取")
                        continue
                    # 更新位置（可能有小幅变化）
                    target_obj_position = self.graspable_objects[target_obj_name]

                self.get_logger().info(
                    f"开始抓取对象: {target_obj_name} at {target_obj_position}"
                )

                if self.grasp_object(target_obj_name, target_obj_position):
                    self.get_logger().info(f"成功执行抓取流程: {target_obj_name}")
                else:
                    self.get_logger().warn(f"抓取流程失败: {target_obj_name}")

            except Exception as e:
                self.get_logger().error(f"抓取任务循环中发生错误: {e}")

    def grasp_object(self, obj_name, obj_position):
        """执行单个对象的抓取"""
        try:
            # 1. 回到默认位姿
            self.get_logger().info("1. 回到默认位姿")
            if self.shutdown_flag:
                return False

            if not self.set_gripper_with_retry(
                0 * self.arm_controller.DEG_TO_RAD, context="确保夹爪松开"
            ):
                return False
            if not self.move_to_default_pose():
                return False

            # 2. 进入预抓取姿态
            self.get_logger().info("2. 进入预抓取姿态")
            if self.shutdown_flag:
                return False

            pre_grasp_position = [
                obj_position[0],
                obj_position[1],
                obj_position[2] + self.pregrasp_height,
            ]
            if not self.move_to_grasp_pose(pre_grasp_position, is_pre_grasp=True):
                return False

            # 3. 进入抓取姿态
            self.get_logger().info("3. 进入抓取姿态")
            if self.shutdown_flag:
                return False

            if not self.move_to_grasp_pose(obj_position, is_pre_grasp=False):
                return False

            # 4. 夹爪夹紧
            self.get_logger().info("4. 夹爪夹紧")
            if self.shutdown_flag:
                return False

            if not self.set_gripper_with_retry(
                100 * self.arm_controller.DEG_TO_RAD, context="夹爪夹紧"
            ):
                return False

            # 5. 再次进入预抓取姿态
            self.get_logger().info("5. 再次进入预抓取姿态")
            if self.shutdown_flag:
                return False

            if not self.move_to_grasp_pose(pre_grasp_position, is_pre_grasp=True):
                return False

            # 6. 回到默认位姿
            self.get_logger().info("6. 回到默认位姿")
            if self.shutdown_flag:
                return False

            if not self.move_to_default_pose():
                return False

            # 7. 进入释放位姿
            self.get_logger().info("7. 进入释放位姿")
            if self.shutdown_flag:
                return False

            if not self.set_joint_angles_with_retry(
                self.release_joint_rad, context="进入释放位姿"
            ):
                return False

            # 8. 夹爪松开
            self.get_logger().info("8. 夹爪松开")
            if self.shutdown_flag:
                return False

            if not self.set_gripper_with_retry(
                0 * self.arm_controller.DEG_TO_RAD, context="夹爪松开"
            ):
                return False
            
            return True

        except Exception as e:
            self.get_logger().error(f"抓取过程中发生错误: {e}")
            return False

    def move_to_default_pose(self):
        """移动到默认位姿（顺序：joint0→joint1→...→joint5）"""
        try:
            current_angles = self.arm_controller.read_joint_angles()
            if current_angles is None:
                self.get_logger().error("无法读取当前关节角度")
                return False

            # 顺序移动关节（从索引0到索引5）
            for i in range(6):  # 0, 1, 2, 3, 4, 5
                target_angles = current_angles.copy()
                target_angles[i] = self.default_joint_rad[i]

                if not self.set_joint_angles_with_retry(
                    target_angles, context=f"移动关节{i+1}到默认位置"  # 显示为joint1到joint6
                ):
                    return False

                current_angles = target_angles

            return True

        except Exception as e:
            self.get_logger().error(f"移动到默认位姿时发生错误: {e}")
            return False

    def move_to_grasp_pose(self, target_position, is_pre_grasp=False):
        """移动到抓取姿态"""
        try:
            # 计算yaw角（从x轴正方向到目标点的角度）
            yaw = math.atan2(target_position[1], target_position[0])

            # 尝试不同的pitch角度
            for pitch_deg in range(180, -60, -3):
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

                    if self.set_joint_angles_with_retry(
                        target_angles, context=f"执行{pose_type}运动"
                    ):
                        return True
                    else:
                        self.get_logger().warn(
                            f"执行{pose_type}运动时，底层关节控制失败"
                        )
                        return False
                else:
                    self.get_logger().info(f"逆运动学求解失败 - pitch: {pitch_deg}°")

            self.get_logger().error("所有pitch角度都无法求解或执行")
            return False

        except Exception as e:
            self.get_logger().error(f"移动到抓取姿态时发生错误: {e}")
            return False

    def set_joint_angles_with_retry(
        self, target_angles, max_retries=5, timeout=3.0, context=""
    ):
        """
        设置关节角度，支持重试机制

        Args:
            target_angles: 目标关节角度列表
            max_retries: 最大重试次数，默认5次
            timeout: 每次尝试的超时时间，默认3.0秒
            context: 上下文信息，用于日志记录

        Returns:
            bool: 成功返回True，失败返回False
        """
        for attempt in range(max_retries):
            try:
                success = self.arm_controller.set_joint_angles(
                    target_angles, wait_for_completion=True, timeout=timeout
                )

                if success:
                    return True
                else:
                    self.get_logger().warn(f"{context}失败，第{attempt + 1}次尝试")
                    if attempt < max_retries - 1:  # 不是最后一次尝试
                        time.sleep(0.1)

            except Exception as e:
                self.get_logger().warn(f"{context}异常: {e}，第{attempt + 1}次尝试")
                if attempt < max_retries - 1:  # 不是最后一次尝试
                    time.sleep(0.1)

        self.get_logger().error(f"{context}失败，已尝试{max_retries}次")
        return False

    def set_gripper_with_retry(
        self, gripper_angle, max_retries=5, timeout=3.0, context=""
    ):
        """
        设置夹爪角度，支持重试机制

        Args:
            gripper_angle: 目标夹爪角度
            max_retries: 最大重试次数，默认5次
            timeout: 每次尝试的超时时间，默认3.0秒
            context: 上下文信息，用于日志记录

        Returns:
            bool: 成功返回True，失败返回False
        """
        for attempt in range(max_retries):
            try:
                success = self.arm_controller.set_gripper(
                    gripper_angle, wait_for_completion=True, timeout=timeout
                )

                if success:
                    return True
                else:
                    self.get_logger().warn(f"{context}失败，第{attempt + 1}次尝试")
                    if attempt < max_retries - 1:  # 不是最后一次尝试
                        time.sleep(0.1)

            except Exception as e:
                self.get_logger().warn(f"{context}异常: {e}，第{attempt + 1}次尝试")
                if attempt < max_retries - 1:  # 不是最后一次尝试
                    time.sleep(0.1)

        self.get_logger().error(f"{context}失败，已尝试{max_retries}次")
        return False

    def chassis_stop_callback(self, msg):
        """处理底盘停止信号"""
        with self.chassis_stop_lock:
            self.chassis_stop_signal = msg.data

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

        # 设置关闭标志，立即停止所有任务
        self.shutdown_flag = True

        # 立即停止机械臂并确保夹爪松开
        try:
            self.get_logger().info("紧急停止：确保夹爪松开")
            
            # 检查机械臂是否连接
            if hasattr(self.arm_controller, 'serial_comm') and self.arm_controller.serial_comm:
                # 只松开夹爪
                self.get_logger().info("松开夹爪...")
                if not self.set_gripper_with_retry(
                    0 * self.arm_controller.DEG_TO_RAD, context="紧急停止松开夹爪"
                ):
                    self.get_logger().warn("松开夹爪失败，但继续执行关闭流程")
                else:
                    self.get_logger().info("夹爪已松开")
                    
            else:
                self.get_logger().warn("机械臂连接不可用，跳过夹爪操作")
                    
        except Exception as e:
            self.get_logger().error(f"关闭时夹爪操作异常: {e}")

        # 断开机械臂连接
        try:
            self.arm_controller.disconnect()
            self.get_logger().info("机械臂连接已断开")
        except Exception as e:
            self.get_logger().error(f"断开机械臂连接时发生错误: {e}")

        self.get_logger().info("自动抓取系统已关闭")

def main(args=None):
    """主函数"""
    rclpy.init(args=args)

    auto_grasp_system = None
    shutdown_initiated = False

    def signal_handler(signum, frame):
        """信号处理器"""
        nonlocal shutdown_initiated
        if shutdown_initiated:
            return
        shutdown_initiated = True
        
        print(f"\n接收到退出信号({signum})，正在安全关闭...")
        if auto_grasp_system:
            auto_grasp_system.shutdown_system()

    # 注册信号处理器
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        # 创建自动抓取系统
        auto_grasp_system = AutoGraspSystem()
        auto_grasp_system.get_logger().info("自动抓取系统启动完成，等待消息...")

        # 使用循环和 spin_once 替代 spin
        loop_count = 0
        while rclpy.ok() and not shutdown_initiated:
            rclpy.spin_once(auto_grasp_system, timeout_sec=0.1)
            
            # 每10秒输出一次状态信息
            loop_count += 1
            if loop_count % 100 == 0:  # 0.1 * 100 = 10秒
                auto_grasp_system.get_logger().info(
                    f"可抓取对象: {auto_grasp_system.graspable_objects}"
                )
            
            time.sleep(0.01)  # 避免过度占用CPU

    except KeyboardInterrupt:
        print("程序被用户中断")
    except Exception as e:
        print(f"程序发生错误: {e}")
    finally:
        # 清理资源
        if auto_grasp_system and not shutdown_initiated:
            auto_grasp_system.shutdown_system()
        
        if auto_grasp_system:
            try:
                auto_grasp_system.destroy_node()
            except:
                pass
        
        if rclpy.ok():
            rclpy.shutdown()
        
        print("程序已完全退出")

if __name__ == "__main__":
    main()
