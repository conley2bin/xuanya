#!/usr/bin/env python3
# coding=utf-8

"""
机械臂工作空间监控器
订阅底盘抓取对象信息，检查对象是否进入机械臂工作空间
如果有对象进入工作空间，则发送停止信号
如果没有抓取对象持续一定时间，则发送停止信号为False
"""

import os
import sys
import json
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import numpy as np
from std_msgs.msg import String, Bool
from threading import Lock
import time


class GraspableChassisStop(Node):
    def __init__(self):
        """初始化工作空间监控器"""
        super().__init__("graspable_chassis_stop")

        # 获取脚本所在目录
        script_dir = os.path.dirname(os.path.abspath(__file__))
        project_root = os.path.dirname(script_dir)

        # 配置文件路径
        workspace_config_path = os.path.join(
            project_root, "config", "workspace_config.yaml"
        )
        grasp_object_config_path = os.path.join(
            project_root, "config", "grasp_object_config.yaml"
        )

        # 加载配置
        self.workspace_config = self.load_workspace_config(workspace_config_path)
        self.grasp_config = self.load_grasp_object_config(grasp_object_config_path)

        # 从配置中获取抓取对象列表和时间戳超时
        self.grasp_objects = self.grasp_config.get(
            "grasp_objects", ["Red", "Orange", "Yellow", "Green", "Blue", "Purple"]
        )
        # 时间戳超时阈值
        self.timestamp_timeout = self.grasp_config.get("timestamp_timeout", 2)
        # 没有抓取对象时的超时时间
        self.no_grasp_objects_timeout = self.grasp_config.get(
            "no_grasp_objects_timeout", 1.5
        )

        # 加载相机位姿配置
        camera_pose = self.grasp_config.get("camera_pose", {})
        self.camera_position = np.array(camera_pose.get("position", [0.077, 0.0, 0.035]))
        self.camera_orientation = np.array(camera_pose.get("orientation", [0.0, 0.0, 0.0, 1.0]))

        # 保证夹爪末端抓取的偏移量
        self.gripper_offset = self.grasp_config.get("gripper_offset", [0.0, 0.0, 0.015])

        # 当前检测到的有效对象信息
        self.current_valid_objects = {}
        self.objects_lock = Lock()

        # 是否有对象在工作空间内
        self.objects_in_workspace = False
        # 记录工作空间内的对象列表
        self.objects_in_workspace_list = []
        self.workspace_status_lock = Lock()

        # 追踪没有抓取对象的时间
        self.last_grasp_object_time = time.time()  # 上次检测到抓取对象的时间
        self.no_grasp_objects_timer_lock = Lock()

        # 设置QoS配置
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # ROS订阅者和发布者
        self.object_subscriber = self.create_subscription(
            String, "camera/target_object", self.object_callback, qos_profile
        )

        self.stop_publisher = self.create_publisher(
            Bool, "xuanya/graspable_chassis_stop", qos_profile
        )

        # 创建定时器，50Hz发布频率
        self.timer = self.create_timer(1 / 50, self.publish_stop_signal)

        self.get_logger().info("机械臂工作空间监控器已启动")
        self.get_logger().info(f"监控对象: {self.grasp_objects}")
        self.get_logger().info(
            f"工作空间配置: {len(self.workspace_config.get('workspace_height_intervals', []))} 个高度区间"
        )
        self.get_logger().info(f"时间戳超时阈值: {self.timestamp_timeout} 秒")
        self.get_logger().info(
            f"没有抓取对象超时阈值: {self.no_grasp_objects_timeout} 秒"
        )
        self.get_logger().info(
            f"相机位姿: {self.camera_position}, {self.camera_orientation}"
        )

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

    def load_workspace_config(self, workspace_config_path):
        """加载工作空间配置文件"""
        try:
            with open(workspace_config_path, "r", encoding="utf-8") as file:
                config = yaml.safe_load(file)

            self.get_logger().info(f"工作空间配置文件加载成功: {workspace_config_path}")
            return config

        except FileNotFoundError:
            self.get_logger().error(f"工作空间配置文件未找到: {workspace_config_path}")
            sys.exit(1)
        except yaml.YAMLError as e:
            self.get_logger().error(f"工作空间配置文件解析错误: {e}")
            sys.exit(1)
        except Exception as e:
            self.get_logger().error(f"加载工作空间配置文件时发生错误: {e}")
            sys.exit(1)

    def load_grasp_object_config(self, grasp_object_config_path):
        """加载抓取对象配置文件"""
        try:
            with open(grasp_object_config_path, "r", encoding="utf-8") as file:
                config = yaml.safe_load(file)

            self.get_logger().info(
                f"抓取对象配置文件加载成功: {grasp_object_config_path}"
            )
            return config

        except FileNotFoundError:
            self.get_logger().error(
                f"抓取对象配置文件未找到: {grasp_object_config_path}"
            )
            # 使用默认配置
            default_config = {
                "grasp_objects": ["Red", "Orange", "Yellow", "Green", "Blue", "Purple"],
                "timestamp_timeout": 2.0,
                "no_grasp_objects_timeout": 2.0,
                "camera_pose": {
                    "position": [0.077, 0.0, 0.035],
                    "orientation": [0.0, 0.0, 0.0, 1.0],
                },
            }
            self.get_logger().warn(f"使用默认抓取对象配置: {default_config}")
            return default_config
        except yaml.YAMLError as e:
            self.get_logger().error(f"抓取对象配置文件解析错误: {e}")
            sys.exit(1)
        except Exception as e:
            self.get_logger().error(f"加载抓取对象配置文件时发生错误: {e}")
            sys.exit(1)

    def object_callback(self, msg):
        """处理抓取对象消息"""
        try:
            # 解析JSON消息
            data = json.loads(msg.data)
            current_time = time.time()
            
            # 检查是否为null（相机未识别到任何对象）
            if data is None:
                # self.get_logger().warn("相机未识别到任何对象")
                
                # 清空当前有效对象
                with self.objects_lock:
                    self.current_valid_objects = {}
                
                # 更新没有抓取对象的计时器
                with self.no_grasp_objects_timer_lock:
                    no_grasp_duration = current_time - self.last_grasp_object_time
                    self.get_logger().debug(
                        f"没有有效抓取对象持续时间: {no_grasp_duration:.3f}s / {self.no_grasp_objects_timeout}s"
                    )
                
                # 检查工作空间（会清空所有工作空间内的对象）
                self.check_workspace_occupation()
                return
            
            has_valid_grasp_objects = False  # 追踪是否有有效的抓取对象

            # 更新对象信息
            with self.objects_lock:
                self.current_valid_objects = {}

                # 处理接收到的对象
                for obj_name, obj_data in data.items():
                    # 验证数据格式
                    if (
                        isinstance(obj_data, dict)
                        and "position" in obj_data
                        and "timestamp" in obj_data
                    ):
                        camera_position = obj_data["position"]
                        timestamp = obj_data["timestamp"]

                        # 检查位置数据格式
                        if isinstance(camera_position, list) and len(camera_position) >= 3:
                            # 首先检查时间戳是否超时
                            time_diff = current_time - timestamp

                            if time_diff <= self.timestamp_timeout:
                                # 时间戳有效，再检查对象是否在监控列表中
                                if obj_name in self.grasp_objects:
                                    # 将相机坐标转换为底盘坐标
                                    base_position = self.transform_camera_to_base(camera_position)
                                    # 确保底盘坐标系位置加上夹爪偏移量
                                    base_position = (np.array(base_position) + np.array(self.gripper_offset)).tolist()
                                    
                                    # 对象在监控列表中且时间戳有效，保存对象信息
                                    self.current_valid_objects[obj_name] = {
                                        "position": base_position,  # 使用底盘坐标系位置
                                        "timestamp": timestamp,
                                        "time_diff": time_diff,
                                    }
                                    has_valid_grasp_objects = True
                                    self.get_logger().debug(
                                        f"更新对象 {obj_name}: 相机坐标{camera_position[:3]} -> 底盘坐标{base_position}, 时间差: {time_diff:.3f}s"
                                    )
                                else:
                                    # 对象不在监控列表中
                                    self.get_logger().debug(
                                        f"对象 {obj_name} 不在监控列表中"
                                    )
                            else:
                                # 时间戳过期
                                self.get_logger().debug(
                                    f"对象 {obj_name} 时间戳过期: {time_diff:.3f}s > {self.timestamp_timeout}s"
                                )
                        else:
                            self.get_logger().warn(
                                f"对象 {obj_name} 位置数据格式不正确: {camera_position}"
                            )
                    else:
                        self.get_logger().warn(
                            f"对象 {obj_name} 数据格式不正确: {obj_data}"
                        )

            # 更新没有抓取对象的计时器
            with self.no_grasp_objects_timer_lock:
                if has_valid_grasp_objects:
                    # 有有效的抓取对象，更新时间戳
                    self.last_grasp_object_time = current_time
                    self.get_logger().debug(f"检测到有效抓取对象，更新时间戳: {current_time}")
                else:
                    # 没有有效的抓取对象，检查是否超时
                    no_grasp_duration = current_time - self.last_grasp_object_time
                    self.get_logger().debug(
                        f"没有有效抓取对象持续时间: {no_grasp_duration:.3f}s / {self.no_grasp_objects_timeout}s"
                    )

            # 检查工作空间
            self.check_workspace_occupation()

        except json.JSONDecodeError as e:
            self.get_logger().warn(f"JSON解析错误: {e}")
        except Exception as e:
            self.get_logger().error(f"处理对象消息时发生错误: {e}")

    def point_in_workspace(self, position):
        """
        检查点是否在工作空间内

        Args:
            position: [x, y, z] 坐标

        Returns:
            bool: 是否在工作空间内
        """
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
            self.get_logger().error(f"检查软限制时发生错误: {e}")
            return False  # 如果检查失败，默认失败

    def check_workspace_occupation(self):
        """检查是否有对象在工作空间内"""
        with self.objects_lock:
            objects_in_workspace = False
            current_objects_in_workspace_list = []

            for obj_name, obj_data in self.current_valid_objects.items():
                position = obj_data["position"]
                time_diff = obj_data["time_diff"]

                if self.point_in_workspace(position):
                    objects_in_workspace = True
                    current_objects_in_workspace_list.append(obj_name)

            # 更新工作空间状态
            with self.workspace_status_lock:
                previous_status = self.objects_in_workspace
                self.objects_in_workspace = objects_in_workspace
                self.objects_in_workspace_list = current_objects_in_workspace_list

                # 输出当前工作空间状态
                if objects_in_workspace:
                    self.get_logger().info(
                        f"对象进入工作空间: {current_objects_in_workspace_list}"
                    )
                else:
                    self.get_logger().info("所有对象已离开工作空间")

    def should_publish_stop_signal(self):
        """
        判断是否应该发布停止信号

        Returns:
            bool: 是否应该发布停止信号
        """
        current_time = time.time()

        # 检查工作空间状态
        with self.workspace_status_lock:
            if self.objects_in_workspace:
                # 有对象在工作空间内，发送停止信号
                return True

        # 检查没有抓取对象的时间
        with self.no_grasp_objects_timer_lock:
            no_grasp_duration = current_time - self.last_grasp_object_time
            if no_grasp_duration > self.no_grasp_objects_timeout:
                # 没有抓取对象超过超时时间，发送不停止信号
                return False

        # 其他情况，根据工作空间状态决定
        with self.workspace_status_lock:
            return self.objects_in_workspace

    def publish_stop_signal(self):
        """发布停止信号"""
        current_time = time.time()

        # 检查没有抓取对象的持续时间
        with self.no_grasp_objects_timer_lock:
            no_grasp_duration = current_time - self.last_grasp_object_time
            no_grasp_timeout_exceeded = (
                no_grasp_duration > self.no_grasp_objects_timeout
            )

        # 创建并发布消息
        stop_msg = Bool()

        if no_grasp_timeout_exceeded:
            # 没有抓取对象超时，强制发布False
            stop_msg.data = False
            self.get_logger().debug(
                f"没有抓取对象超时({no_grasp_duration:.3f}s > {self.no_grasp_objects_timeout}s)，发布停止信号: False"
            )
        else:
            # 正常情况，根据工作空间状态发布
            with self.workspace_status_lock:
                stop_msg.data = self.objects_in_workspace
                self.get_logger().debug(f"正常模式，发布停止信号: {stop_msg.data}")

        self.stop_publisher.publish(stop_msg)

def main(args=None):
    """主函数"""
    rclpy.init(args=args)

    try:
        # 创建监控器
        monitor = GraspableChassisStop()

        # 运行监控
        rclpy.spin(monitor)

    except KeyboardInterrupt:
        print("程序被用户中断")
    except Exception as e:
        print(f"程序发生错误: {e}")
    finally:
        # 清理资源
        if "monitor" in locals():
            monitor.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
