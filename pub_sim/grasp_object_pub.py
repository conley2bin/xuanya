#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import String
import json
import time

class GraspObjectPublisher(Node):
    def __init__(self):
        super().__init__('grasp_object_publisher')
        
        # 设置QoS配置
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # 创建发布者
        self.publisher = self.create_publisher(
            String,
            'chassis/grasp_object',
            qos_profile)
        
        # 创建定时器
        self.timer = self.create_timer(1/50, self.publish_grasp_objects)
        
        # 预定义的抓取对象位置
        self.grasp_objects_data = {
            "Red": {
                "position": [0.3, 0.2, 0.1]
            },
            "Orange": {
                "position": [0.5, 0.4, 0.3]
            },
            "Yellow": {
                "position": [-0.2, -0.3, 0.0]
            },
            "Green": {
                "position": [-0.4, -0.5, 0.4]
            },
            "Blue": {
                "position": [0.1, -0.1, 0.2]
            },
            "Purple": {
                "position": [-0.1, 0.3, 0.15]
            }
        }
        
        self.get_logger().info('Grasp Object Publisher node initialized')
    
    def publish_grasp_objects(self):
        """发布抓取对象数据"""
        try:
            # 创建发布数据的副本，并添加时间戳
            publish_data = {}
            current_time = time.time()
            
            for obj_name, obj_data in self.grasp_objects_data.items():
                publish_data[obj_name] = {
                    "position": obj_data["position"],
                    "timestamp": current_time
                }
            
            # 转换为JSON字符串
            json_string = json.dumps(publish_data, indent=2)
            
            # 创建消息并发布
            msg = String()
            msg.data = json_string
            self.publisher.publish(msg)

            self.get_logger().info(f'Published grasp objects: {json_string}')
            
        except Exception as e:
            self.get_logger().error(f'Error publishing grasp objects: {e}')

def main(args=None):
    rclpy.init(args=args)
    
    node = GraspObjectPublisher()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
