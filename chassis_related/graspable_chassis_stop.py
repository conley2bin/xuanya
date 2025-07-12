#!/usr/bin/env python3
# coding=utf-8

"""
机械臂工作空间监控器
订阅底盘抓取对象信息，检查对象是否进入机械臂工作空间
如果有对象进入工作空间，则发送停止信号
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
        super().__init__('graspable_chassis_stop')
        
        # 获取脚本所在目录
        script_dir = os.path.dirname(os.path.abspath(__file__))
        project_root = os.path.dirname(script_dir)
        
        # 配置文件路径
        workspace_config_path = os.path.join(project_root, 'config', 'workspace_config.yaml')
        grasp_object_config_path = os.path.join(project_root, 'config', 'grasp_object_config.yaml')
        
        # 加载配置
        self.workspace_config = self.load_workspace_config(workspace_config_path)
        self.grasp_config = self.load_grasp_object_config(grasp_object_config_path)
        
        # 从配置中获取抓取对象列表和时间戳超时
        self.grasp_objects = self.grasp_config.get('grasp_objects', ['Red', 'Orange', 'Yellow', 'Green', 'Blue', 'Purple'])
        self.timestamp_timeout = self.grasp_config.get('timestamp_timeout', 1.5)
        
        # 当前检测到的有效对象信息
        self.current_valid_objects = {}
        self.objects_lock = Lock()
        
        # 是否有对象在工作空间内
        self.objects_in_workspace = False
        self.workspace_status_lock = Lock()
        
        # 设置QoS配置
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # ROS订阅者和发布者
        self.object_subscriber = self.create_subscription(
            String,
            'chassis/grasp_object',
            self.object_callback,
            qos_profile
        )
        
        self.stop_publisher = self.create_publisher(
            Bool,
            'xuanya/graspable_chassis_stop',
            qos_profile
        )
        
        # 创建定时器，10Hz发布频率
        self.timer = self.create_timer(0.1, self.publish_stop_signal)
        
        self.get_logger().info("机械臂工作空间监控器已启动")
        self.get_logger().info(f"监控对象: {self.grasp_objects}")
        self.get_logger().info(f"工作空间配置: {len(self.workspace_config.get('workspace_height_intervals', []))} 个高度区间")
        self.get_logger().info(f"时间戳超时阈值: {self.timestamp_timeout} 秒")
        
    def load_workspace_config(self, workspace_config_path):
        """加载工作空间配置文件"""
        try:
            with open(workspace_config_path, 'r', encoding='utf-8') as file:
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
            with open(grasp_object_config_path, 'r', encoding='utf-8') as file:
                config = yaml.safe_load(file)
            
            self.get_logger().info(f"抓取对象配置文件加载成功: {grasp_object_config_path}")
            return config
        
        except FileNotFoundError:
            self.get_logger().error(f"抓取对象配置文件未找到: {grasp_object_config_path}")
            # 使用默认配置
            default_config = {
                'grasp_objects': ['Red', 'Orange', 'Yellow', 'Green', 'Blue', 'Purple'],
                'timestamp_timeout': 1.5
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
            
            # 更新对象信息
            with self.objects_lock:
                self.current_valid_objects = {}
                
                # 处理接收到的对象
                for obj_name, obj_data in data.items():
                    # 验证数据格式
                    if isinstance(obj_data, dict) and 'position' in obj_data and 'timestamp' in obj_data:
                        position = obj_data['position']
                        timestamp = obj_data['timestamp']
                        
                        # 检查位置数据格式
                        if isinstance(position, list) and len(position) >= 3:
                            # 首先检查时间戳是否超时
                            time_diff = current_time - timestamp
                            
                            if time_diff <= self.timestamp_timeout:
                                # 时间戳有效，再检查对象是否在监控列表中
                                if obj_name in self.grasp_objects:
                                    # 对象在监控列表中且时间戳有效，保存对象信息
                                    self.current_valid_objects[obj_name] = {
                                        'position': position[:3],  # 取前3个坐标
                                        'timestamp': timestamp,
                                        'time_diff': time_diff
                                    }
                                    self.get_logger().debug(f"更新对象 {obj_name}: {position[:3]}, 时间差: {time_diff:.3f}s")
                                else:
                                    # 对象不在监控列表中
                                    self.get_logger().debug(f"对象 {obj_name} 不在监控列表中")
                            else:
                                # 时间戳过期
                                self.get_logger().debug(f"对象 {obj_name} 时间戳过期: {time_diff:.3f}s > {self.timestamp_timeout}s")
                        else:
                            self.get_logger().warn(f"对象 {obj_name} 位置数据格式不正确: {position}")
                    else:
                        self.get_logger().warn(f"对象 {obj_name} 数据格式不正确: {obj_data}")
            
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
        
        # 计算极坐标
        polar_radius = np.sqrt(x**2 + y**2)
        angle = np.arctan2(y, x)
        
        # 检查每个高度区间
        for interval in self.workspace_config['workspace_height_intervals']:
            height_range = interval['height_range']
            max_polar_radius = interval['polar_radius']
            angle_range = interval['angle_range']
            
            # 检查高度范围
            if height_range[0] <= z <= height_range[1]:
                # 检查极坐标半径
                if polar_radius <= max_polar_radius:
                    # 检查角度范围
                    if angle_range[0] <= angle <= angle_range[1]:
                        return True
        
        return False
    
    def check_workspace_occupation(self):
        """检查是否有对象在工作空间内"""
        with self.objects_lock:
            objects_in_workspace = False
            objects_in_workspace_list = []
            valid_objects_count = len(self.current_valid_objects)
            
            for obj_name, obj_data in self.current_valid_objects.items():
                position = obj_data['position']
                time_diff = obj_data['time_diff']
                
                if self.point_in_workspace(position):
                    objects_in_workspace = True
                    objects_in_workspace_list.append({
                        'name': obj_name,
                        'position': position,
                        'time_diff': time_diff
                    })
                    self.get_logger().debug(f"对象 {obj_name} 在工作空间内: {position}, 时间差: {time_diff:.3f}s")
                else:
                    self.get_logger().debug(f"对象 {obj_name} 不在工作空间内: {position}")
            
            # 更新工作空间状态
            with self.workspace_status_lock:
                previous_status = self.objects_in_workspace
                self.objects_in_workspace = objects_in_workspace
                
                # 状态变化时记录日志
                if previous_status != objects_in_workspace:
                    if objects_in_workspace:
                        obj_names = [obj['name'] for obj in objects_in_workspace_list]
                        self.get_logger().info(f"检测到对象进入工作空间: {obj_names}")
                    else:
                        self.get_logger().info("所有对象已离开工作空间")
                
                # # 定期记录详细状态
                # if int(time.time()) % 10 == 0:  # 每10秒记录一次
                #     status_msg = f"工作空间内{'有对象' if objects_in_workspace else '无对象'}"
                #     status_msg += f", 话题消息内的有效对象数为{valid_objects_count}"
                #     if objects_in_workspace:
                #         obj_names = [obj['name'] for obj in objects_in_workspace_list]
                #         status_msg += f", 工作空间内对象: {obj_names}"
                #     self.get_logger().info(status_msg)
    
    def publish_stop_signal(self):
        """发布停止信号"""
        with self.workspace_status_lock:
            stop_msg = Bool()
            stop_msg.data = self.objects_in_workspace
            
            self.stop_publisher.publish(stop_msg)
            
            # 调试信息
            self.get_logger().debug(f"发布停止信号: {stop_msg.data}")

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
        if 'monitor' in locals():
            monitor.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
