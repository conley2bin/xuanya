#!/usr/bin/env python3
# coding=utf-8

"""
工作空间配置可视化工具
基于 workspace_config.yaml 文件显示 Alicia Duo 机械臂的近似工作空间
"""

import os
import sys
import yaml
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# 设置matplotlib支持中文显示
plt.rcParams['font.sans-serif'] = ['SimHei', 'DejaVu Sans', 'Arial Unicode MS', 'Microsoft YaHei']
plt.rcParams['axes.unicode_minus'] = False

# 如果上面的字体不可用，尝试系统默认字体
try:
    import matplotlib.font_manager as fm
    font_list = fm.findSystemFonts(fontpaths=None, fontext='ttf')
    chinese_fonts = []
    for font_path in font_list:
        try:
            font_prop = fm.FontProperties(fname=font_path)
            font_name = font_prop.get_name()
            if any(chinese in font_name.lower() for chinese in ['simhei', 'simsun', 'microsoft', 'yahei', 'kai']):
                chinese_fonts.append(font_name)
        except:
            continue
    
    if chinese_fonts:
        plt.rcParams['font.sans-serif'] = chinese_fonts[:3] + ['DejaVu Sans']
        print(f"检测到中文字体: {chinese_fonts[:3]}")
    else:
        print("未检测到中文字体，将使用英文显示")
except:
    print("字体检测失败，使用默认字体")

def create_output_directory(script_dir):
    """创建输出目录"""
    output_dir = os.path.join(script_dir, 'workspace_config_show')
    
    # 如果目录不存在，创建它
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)
        print(f"创建输出目录: {output_dir}")
    else:
        print(f"使用输出目录: {output_dir}")
    
    return output_dir

class WorkspaceConfigVisualizer:
    def __init__(self, config_file_path, output_dir):
        """
        初始化工作空间配置可视化器
        
        Args:
            config_file_path: 配置文件路径
            output_dir: 输出目录路径
        """
        self.config_file_path = config_file_path
        self.workspace_config = None
        self.workspace_intervals = []
        self.full_config = None  # 存储完整配置
        
        # 设置输出目录
        self.output_dir = output_dir
        
        # 加载配置
        self.load_config()
        
    def load_config(self):
        """加载工作空间配置文件"""
        try:
            with open(self.config_file_path, 'r', encoding='utf-8') as file:
                config = yaml.safe_load(file)
                
            self.full_config = config  # 保存完整配置
            self.workspace_intervals = config.get('workspace_height_intervals', [])
            self.workspace_config = config.get('workspace_config', {})
            
            print(f"配置加载成功: {self.config_file_path}")
            print(f"高度区间数量: {len(self.workspace_intervals)}")
            
            # 显示软限制状态
            soft_limits = config.get('soft_limits', {})
            sphere_enabled = soft_limits.get('sphere_exclusion', {}).get('enabled', False)
            rect_enabled = soft_limits.get('rectangular_exclusion', {}).get('enabled', False)
            print(f"软限制状态: 球形禁止区域={sphere_enabled}, 矩形禁止区域={rect_enabled}")
            
        except Exception as e:
            print(f"加载配置文件失败: {e}")
            sys.exit(1)
    
    def generate_workspace_points(self, angle_resolution=36, height_resolution=5):
        """
        根据配置生成工作空间点云
        
        Args:
            angle_resolution: 角度分辨率（每层圆周上的点数）
            height_resolution: 高度分辨率（每个高度区间内的层数）
        """
        workspace_points = []
        excluded_points = []  # 记录被软限制排除的点
        
        print(f"生成工作空间点云...")
        print(f"角度分辨率: {angle_resolution} 点/圆周")
        print(f"高度分辨率: {height_resolution} 层/区间")
        
        # 检查是否启用软限制
        soft_limits_enabled = self.workspace_config.get('soft_limits_enabled', True)
        print(f"软限制: {'启用' if soft_limits_enabled else '禁用'}")
        
        for i, interval in enumerate(self.workspace_intervals):
            height_range = interval['height_range']
            polar_radius = interval['polar_radius']
            angle_range = interval['angle_range']
            
            # 在高度范围内生成多层
            z_values = np.linspace(height_range[0], height_range[1], height_resolution)
            
            # 在角度范围内生成点
            angle_start, angle_end = angle_range
            angles = np.linspace(angle_start, angle_end, angle_resolution)
            
            # 生成该区间的所有点
            for z in z_values:
                for angle in angles:
                    x = polar_radius * np.cos(angle)
                    y = polar_radius * np.sin(angle)
                    point = [x, y, z]
                    
                    # 检查软限制
                    if soft_limits_enabled and not self.check_soft_limits(point):
                        excluded_points.append(point)
                    else:
                        workspace_points.append(point)
        
        workspace_points = np.array(workspace_points)
        excluded_points = np.array(excluded_points) if excluded_points else np.array([]).reshape(0, 3)
        
        print(f"生成点云数量: {len(workspace_points):,}")
        if len(excluded_points) > 0:
            total_points = len(workspace_points) + len(excluded_points)
            print(f"软限制排除点数: {len(excluded_points):,}")
            print(f"排除比例: {len(excluded_points)/total_points*100:.1f}%")
        
        return workspace_points, excluded_points

    def check_soft_limits(self, position):
        """检查位置是否满足软限制要求"""
        x, y, z = position
        
        try:
            soft_limits = self.full_config.get("soft_limits", {})
            
            # 检查球形禁止区域
            sphere_exclusion = soft_limits.get("sphere_exclusion", {})
            if sphere_exclusion.get("enabled", False):
                center = sphere_exclusion.get("center", [0.0, 0.0, 0.0])
                radius = sphere_exclusion.get("radius", 0.2)
                
                # 计算到球心的距离
                distance = np.sqrt((x - center[0])**2 + (y - center[1])**2 + (z - center[2])**2)
                if distance < radius:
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
                    return False
            
            return True
            
        except Exception as e:
            print(f"检查软限制时发生错误: {e}")
            return False  # 如果检查失败，默认失败
    
    def draw_boundary_lines(self, ax, max_radius, z_level=0):
        """绘制±120度边界线"""
        boundary_angles = [-2*np.pi/3, 2*np.pi/3]  # -120°, 120°
        for i, angle in enumerate(boundary_angles):
            x_line = [0, max_radius * np.cos(angle)]
            y_line = [0, max_radius * np.sin(angle)]
            z_line = [z_level, z_level]
            label = '±120°边界' if i == 0 else ''
            ax.plot(x_line, y_line, z_line, 'r--', alpha=0.7, linewidth=2, label=label)
    
    def draw_soft_limits_visualization(self, ax, is_3d=True):
        """绘制软限制区域可视化"""
        try:
            soft_limits = self.full_config.get("soft_limits", {})
            
            # 绘制球形禁止区域
            sphere_exclusion = soft_limits.get("sphere_exclusion", {})
            if sphere_exclusion.get("enabled", False):
                center = sphere_exclusion.get("center", [0.0, 0.0, 0.0])
                radius = sphere_exclusion.get("radius", 0.2)
                
                if is_3d:
                    # 3D球体
                    u = np.linspace(0, 2 * np.pi, 20)
                    v = np.linspace(0, np.pi, 20)
                    x_sphere = radius * np.outer(np.cos(u), np.sin(v)) + center[0]
                    y_sphere = radius * np.outer(np.sin(u), np.sin(v)) + center[1]
                    z_sphere = radius * np.outer(np.ones(np.size(u)), np.cos(v)) + center[2]
                    ax.plot_surface(x_sphere, y_sphere, z_sphere, alpha=0.3, color='red', label='球形禁止区域')
                else:
                    # 2D圆形
                    circle = plt.Circle((center[0], center[1]), radius, alpha=0.3, color='red', label='球形禁止区域')
                    ax.add_patch(circle)
            
            # 绘制矩形禁止区域
            rectangular_exclusion = soft_limits.get("rectangular_exclusion", {})
            if rectangular_exclusion.get("enabled", False):
                bounds = rectangular_exclusion.get("bounds", {})
                x_range = bounds.get("x_range", [-0.1, 0.1])
                y_range = bounds.get("y_range", [-0.1, 0.1])
                z_range = bounds.get("z_range", [-0.1, 0.1])
                
                if is_3d:
                    # 3D长方体的线框
                    x_corners = [x_range[0], x_range[1]]
                    y_corners = [y_range[0], y_range[1]]
                    z_corners = [z_range[0], z_range[1]]
                    
                    # 绘制长方体的边
                    for x in x_corners:
                        for y in y_corners:
                            ax.plot([x, x], [y, y], z_corners, 'orange', alpha=0.7, linewidth=2)
                    for x in x_corners:
                        for z in z_corners:
                            ax.plot([x, x], y_corners, [z, z], 'orange', alpha=0.7, linewidth=2)
                    for y in y_corners:
                        for z in z_corners:
                            ax.plot(x_corners, [y, y], [z, z], 'orange', alpha=0.7, linewidth=2)
                else:
                    # 2D矩形
                    rect_width = x_range[1] - x_range[0]
                    rect_height = y_range[1] - y_range[0]
                    rect = plt.Rectangle((x_range[0], y_range[0]), rect_width, rect_height, 
                                       alpha=0.3, color='orange', label='矩形禁止区域')
                    ax.add_patch(rect)
                    
        except Exception as e:
            print(f"绘制软限制可视化时发生错误: {e}")
    
    def create_3d_visualization(self, workspace_points, excluded_points=None, save_image=True):
        """创建3D可视化"""
        print("创建3D可视化...")
        
        # 设置matplotlib为非交互模式
        plt.ioff()
        
        # 创建图形
        fig = plt.figure(figsize=(20, 15))
        
        # 主要3D视图
        ax1 = fig.add_subplot(2, 2, 1, projection='3d')
        
        # 绘制工作空间点云
        if len(workspace_points) > 0:
            ax1.scatter(workspace_points[:, 0], workspace_points[:, 1], workspace_points[:, 2], 
                        alpha=0.6, s=1, c=workspace_points[:, 2], cmap='viridis', 
                        label='有效工作空间')
        
        # 绘制被排除的点（如果有）
        if excluded_points is not None and len(excluded_points) > 0:
            ax1.scatter(excluded_points[:, 0], excluded_points[:, 1], excluded_points[:, 2], 
                        alpha=0.3, s=0.5, c='red', marker='x', label='软限制排除区域')
        
        # 绘制软限制区域
        self.draw_soft_limits_visualization(ax1, is_3d=True)
        
        # 绘制坐标轴原点
        ax1.scatter([0], [0], [0], c='red', s=100, marker='o', label='基座')
        
        # 计算并绘制边界线
        if len(workspace_points) > 0:
            max_radius = np.sqrt(workspace_points[:, 0]**2 + workspace_points[:, 1]**2).max()
            z_center = (workspace_points[:, 2].min() + workspace_points[:, 2].max()) / 2
            self.draw_boundary_lines(ax1, max_radius, z_center)
        
        ax1.set_xlabel('X (m)')
        ax1.set_ylabel('Y (m)')
        ax1.set_zlabel('Z (m)')
        ax1.set_title('Alicia Duo 机械臂近似工作空间 - 3D视图（含软限制）')
        ax1.legend()
        
        # 添加颜色条
        if len(workspace_points) > 0:
            try:
                cbar = plt.colorbar(ax1.collections[0], ax=ax1, shrink=0.8)
                cbar.set_label('高度 (m)')
            except:
                pass
        
        # XY平面投影
        ax2 = fig.add_subplot(2, 2, 2)
        if len(workspace_points) > 0:
            scatter = ax2.scatter(workspace_points[:, 0], workspace_points[:, 1], 
                                alpha=0.6, s=1, c=workspace_points[:, 2], cmap='viridis')
            
            # 绘制被排除的点
            if excluded_points is not None and len(excluded_points) > 0:
                ax2.scatter(excluded_points[:, 0], excluded_points[:, 1], 
                           alpha=0.3, s=0.5, c='red', marker='x', label='软限制排除')
            
            # 绘制软限制区域
            self.draw_soft_limits_visualization(ax2, is_3d=False)
            
            ax2.scatter([0], [0], c='red', s=100, marker='o')
            
            # 绘制边界线
            max_radius = np.sqrt(workspace_points[:, 0]**2 + workspace_points[:, 1]**2).max()
            boundary_angles = [-2*np.pi/3, 2*np.pi/3]
            for i, angle in enumerate(boundary_angles):
                x_line = [0, max_radius * np.cos(angle)]
                y_line = [0, max_radius * np.sin(angle)]
                label = '±120°边界' if i == 0 else ''
                ax2.plot(x_line, y_line, 'r--', alpha=0.7, linewidth=2, label=label)
            
            # 添加颜色条
            try:
                cbar2 = plt.colorbar(scatter, ax=ax2)
                cbar2.set_label('高度 (m)')
            except:
                pass
        
        ax2.set_xlabel('X (m)')
        ax2.set_ylabel('Y (m)')
        ax2.set_title('XY平面投影 (俯视图) - 含软限制')
        ax2.grid(True, alpha=0.3)
        ax2.set_aspect('equal')
        ax2.legend()
        
        # XZ平面投影
        ax3 = fig.add_subplot(2, 2, 3)
        if len(workspace_points) > 0:
            ax3.scatter(workspace_points[:, 0], workspace_points[:, 2], 
                        alpha=0.6, s=1, c=workspace_points[:, 1], cmap='plasma')
            if excluded_points is not None and len(excluded_points) > 0:
                ax3.scatter(excluded_points[:, 0], excluded_points[:, 2], 
                           alpha=0.3, s=0.5, c='red', marker='x')
        ax3.scatter([0], [0], c='red', s=100, marker='o')
        ax3.set_xlabel('X (m)')
        ax3.set_ylabel('Z (m)')
        ax3.set_title('XZ平面投影 (侧视图)')
        ax3.grid(True, alpha=0.3)
        
        # YZ平面投影
        ax4 = fig.add_subplot(2, 2, 4)
        if len(workspace_points) > 0:
            ax4.scatter(workspace_points[:, 1], workspace_points[:, 2], 
                        alpha=0.6, s=1, c=workspace_points[:, 0], cmap='plasma')
            if excluded_points is not None and len(excluded_points) > 0:
                ax4.scatter(excluded_points[:, 1], excluded_points[:, 2], 
                           alpha=0.3, s=0.5, c='red', marker='x')
        ax4.scatter([0], [0], c='red', s=100, marker='o')
        ax4.set_xlabel('Y (m)')
        ax4.set_ylabel('Z (m)')
        ax4.set_title('YZ平面投影 (正视图)')
        ax4.grid(True, alpha=0.3)
        
        plt.tight_layout()
        
        if save_image:
            # 保存图像
            output_file = os.path.join(self.output_dir, 'workspace_config_3d_visualization.png')
            plt.savefig(output_file, dpi=300, bbox_inches='tight')
            print(f"3D可视化图像已保存: {output_file}")
        
        # 关闭图形以释放内存
        plt.close(fig)
        
        # 恢复交互模式
        plt.ion()
        
    def create_height_profile_plot(self, save_image=True):
        """创建高度-半径剖面图"""
        print("创建高度-半径剖面图...")
        
        # 设置matplotlib为非交互模式
        plt.ioff()
        
        # 提取高度和半径数据
        heights = []
        radii = []
        
        for interval in self.workspace_intervals:
            height_center = (interval['height_range'][0] + interval['height_range'][1]) / 2
            heights.append(height_center)
            radii.append(interval['polar_radius'])
        
        # 创建图形
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6))
        
        # 高度-半径关系图
        ax1.plot(radii, heights, 'b-o', linewidth=2, markersize=4)
        ax1.set_xlabel('极坐标半径 (m)')
        ax1.set_ylabel('高度 (m)')
        ax1.set_title('工作空间高度-半径剖面')
        ax1.grid(True, alpha=0.3)
        
        # 添加最大半径线
        max_radius = max(radii)
        ax1.axvline(x=max_radius, color='r', linestyle='--', alpha=0.7, 
                    label=f'最大半径: {max_radius:.3f}m')
        ax1.legend()
        
        # 高度区间可视化
        ax2.barh(range(len(heights)), radii, height=0.8, alpha=0.7, color='skyblue')
        ax2.set_xlabel('极坐标半径 (m)')
        ax2.set_ylabel('高度区间索引')
        ax2.set_title('各高度区间的半径分布')
        ax2.grid(True, alpha=0.3)
        
        # 添加高度标签
        for i, (height, radius) in enumerate(zip(heights, radii)):
            ax2.text(radius + 0.01, i, f'{height:.3f}m', 
                    va='center', fontsize=8)
        
        plt.tight_layout()
        
        if save_image:
            output_file = os.path.join(self.output_dir, 'workspace_config_height_profile.png')
            plt.savefig(output_file, dpi=300, bbox_inches='tight')
            print(f"高度-半径剖面图已保存: {output_file}")
        
        # 关闭图形以释放内存
        plt.close(fig)
        
        # 恢复交互模式
        plt.ion()
        
    def analyze_workspace_bounds(self, workspace_points, excluded_points=None):
        """分析工作空间边界"""
        print("\n" + "="*70)
        print("近似工作空间分析结果:")
        print("="*70)
        
        if len(workspace_points) > 0:
            # 计算边界
            x_min, x_max = workspace_points[:, 0].min(), workspace_points[:, 0].max()
            y_min, y_max = workspace_points[:, 1].min(), workspace_points[:, 1].max()
            z_min, z_max = workspace_points[:, 2].min(), workspace_points[:, 2].max()
            
            # 计算中心点
            center_x = (x_min + x_max) / 2
            center_y = (y_min + y_max) / 2
            center_z = (z_min + z_max) / 2
            
            # 计算到达半径
            distances = np.sqrt(workspace_points[:, 0]**2 + workspace_points[:, 1]**2)
            reach_radius_max = distances.max()
            reach_radius_min = distances.min()
            
            # 计算工作空间体积（近似）
            volume = (x_max - x_min) * (y_max - y_min) * (z_max - z_min)
            
            print(f"有效工作空间点数: {len(workspace_points):,}")
            if excluded_points is not None:
                total_points = len(workspace_points) + len(excluded_points)
                exclusion_rate = len(excluded_points) / total_points * 100 if total_points > 0 else 0
                print(f"软限制排除点数: {len(excluded_points):,}")
                print(f"排除率: {exclusion_rate:.1f}%")
                print(f"总生成点数: {total_points:,}")
            
            print(f"X轴范围: {x_min:.3f} ~ {x_max:.3f} 米 (跨度: {x_max-x_min:.3f}米)")
            print(f"Y轴范围: {y_min:.3f} ~ {y_max:.3f} 米 (跨度: {y_max-y_min:.3f}米)")
            print(f"Z轴范围: {z_min:.3f} ~ {z_max:.3f} 米 (跨度: {z_max-z_min:.3f}米)")
            print(f"工作空间中心: ({center_x:.3f}, {center_y:.3f}, {center_z:.3f})")
            print(f"水平到达半径: {reach_radius_min:.3f} ~ {reach_radius_max:.3f} 米")
            print(f"近似工作空间体积: {volume:.6f} 立方米")
        else:
            print("警告: 没有有效的工作空间点")
            x_min = x_max = y_min = y_max = z_min = z_max = 0
            center_x = center_y = center_z = 0
            reach_radius_min = reach_radius_max = 0
            volume = 0
        
        # 软限制信息
        print(f"\n软限制配置:")
        soft_limits = self.full_config.get('soft_limits', {})
        
        # 球形禁止区域
        sphere_exclusion = soft_limits.get('sphere_exclusion', {})
        if sphere_exclusion.get('enabled', False):
            center = sphere_exclusion.get('center', [0.0, 0.0, 0.0])
            radius = sphere_exclusion.get('radius', 0.2)
            description = sphere_exclusion.get('description', '')
            print(f"  球形禁止区域: 启用")
            print(f"    中心: ({center[0]}, {center[1]}, {center[2]})")
            print(f"    半径: {radius} 米")
            if description:
                print(f"    说明: {description}")
        else:
            print(f"  球形禁止区域: 禁用")
        
        # 矩形禁止区域
        rect_exclusion = soft_limits.get('rectangular_exclusion', {})
        if rect_exclusion.get('enabled', False):
            bounds = rect_exclusion.get('bounds', {})
            x_range = bounds.get('x_range', [-0.1, 0.1])
            y_range = bounds.get('y_range', [-0.1, 0.1])
            z_range = bounds.get('z_range', [-0.1, 0.1])
            description = rect_exclusion.get('description', '')
            print(f"  矩形禁止区域: 启用")
            print(f"    X范围: [{x_range[0]}, {x_range[1]}] 米")
            print(f"    Y范围: [{y_range[0]}, {y_range[1]}] 米")
            print(f"    Z范围: [{z_range[0]}, {z_range[1]}] 米")
            if description:
                print(f"    说明: {description}")
        else:
            print(f"  矩形禁止区域: 禁用")
        
        # 配置信息
        print(f"\n配置信息:")
        print(f"高度区间数量: {len(self.workspace_intervals)}")
        print(f"总高度范围: {self.workspace_config.get('total_height_range', 'N/A')}")
        print(f"最大极坐标半径: {self.workspace_config.get('max_polar_radius', 'N/A')}")
        print(f"安全裕度: {self.workspace_config.get('safety_margin', 'N/A')}")
        print(f"软限制启用: {self.workspace_config.get('soft_limits_enabled', True)}")
        print("="*70)
        
        # 保存分析结果到文件
        bounds_info = {
            'bounds': {'x': (x_min, x_max), 'y': (y_min, y_max), 'z': (z_min, z_max)},
            'center': (center_x, center_y, center_z),
            'reach_radius': (reach_radius_min, reach_radius_max),
            'volume': volume,
            'valid_points': len(workspace_points),
            'excluded_points': len(excluded_points) if excluded_points is not None else 0
        }
        
        self.save_analysis_report(workspace_points, bounds_info, excluded_points)
        
        return bounds_info
    
    def save_analysis_report(self, workspace_points, bounds_info, excluded_points=None):
        """保存分析报告到文件"""
        report_file = os.path.join(self.output_dir, 'workspace_config_analysis_report.txt')
        
        with open(report_file, 'w', encoding='utf-8') as f:
            f.write("Alicia Duo 机械臂近似工作空间分析报告\n")
            f.write("="*60 + "\n\n")
            
            f.write("基于配置文件的近似工作空间分析\n")
            f.write(f"配置文件: {os.path.basename(self.config_file_path)}\n")
            f.write(f"生成时间: {__import__('datetime').datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n")
            
            # 基本信息
            bounds = bounds_info['bounds']
            center = bounds_info['center']
            reach_radius = bounds_info['reach_radius']
            volume = bounds_info['volume']
            valid_points = bounds_info['valid_points']
            excluded_points_count = bounds_info['excluded_points']
            
            f.write("工作空间统计:\n")
            f.write(f"  有效工作空间点数: {valid_points:,}\n")
            if excluded_points_count > 0:
                total_points = valid_points + excluded_points_count
                exclusion_rate = excluded_points_count / total_points * 100
                f.write(f"  软限制排除点数: {excluded_points_count:,}\n")
                f.write(f"  排除率: {exclusion_rate:.1f}%\n")
                f.write(f"  总生成点数: {total_points:,}\n")
            f.write("\n")
            
            f.write("工作空间边界:\n")
            f.write(f"  X轴范围: {bounds['x'][0]:.3f} ~ {bounds['x'][1]:.3f} 米 (跨度: {bounds['x'][1]-bounds['x'][0]:.3f}米)\n")
            f.write(f"  Y轴范围: {bounds['y'][0]:.3f} ~ {bounds['y'][1]:.3f} 米 (跨度: {bounds['y'][1]-bounds['y'][0]:.3f}米)\n")
            f.write(f"  Z轴范围: {bounds['z'][0]:.3f} ~ {bounds['z'][1]:.3f} 米 (跨度: {bounds['z'][1]-bounds['z'][0]:.3f}米)\n\n")
            
            f.write("工作空间特征:\n")
            f.write(f"  工作空间中心: ({center[0]:.3f}, {center[1]:.3f}, {center[2]:.3f})\n")
            f.write(f"  水平到达半径: {reach_radius[0]:.3f} ~ {reach_radius[1]:.3f} 米\n")
            f.write(f"  近似工作空间体积: {volume:.6f} 立方米\n\n")
            
            # 软限制配置
            f.write("软限制配置:\n")
            soft_limits = self.full_config.get('soft_limits', {})
            
            # 球形禁止区域
            sphere_exclusion = soft_limits.get('sphere_exclusion', {})
            if sphere_exclusion.get('enabled', False):
                center_sphere = sphere_exclusion.get('center', [0.0, 0.0, 0.0])
                radius = sphere_exclusion.get('radius', 0.2)
                description = sphere_exclusion.get('description', '')
                f.write(f"  球形禁止区域: 启用\n")
                f.write(f"    中心: ({center_sphere[0]}, {center_sphere[1]}, {center_sphere[2]})\n")
                f.write(f"    半径: {radius} 米\n")
                if description:
                    f.write(f"    说明: {description}\n")
            else:
                f.write(f"  球形禁止区域: 禁用\n")
            
            # 矩形禁止区域
            rect_exclusion = soft_limits.get('rectangular_exclusion', {})
            if rect_exclusion.get('enabled', False):
                bounds_rect = rect_exclusion.get('bounds', {})
                x_range = bounds_rect.get('x_range', [-0.1, 0.1])
                y_range = bounds_rect.get('y_range', [-0.1, 0.1])
                z_range = bounds_rect.get('z_range', [-0.1, 0.1])
                description = rect_exclusion.get('description', '')
                f.write(f"  矩形禁止区域: 启用\n")
                f.write(f"    X范围: [{x_range[0]}, {x_range[1]}] 米\n")
                f.write(f"    Y范围: [{y_range[0]}, {y_range[1]}] 米\n")
                f.write(f"    Z范围: [{z_range[0]}, {z_range[1]}] 米\n")
                if description:
                    f.write(f"    说明: {description}\n")
            else:
                f.write(f"  矩形禁止区域: 禁用\n")
            f.write("\n")
            
            # 配置信息
            f.write("配置信息:\n")
            f.write(f"  高度区间数量: {len(self.workspace_intervals)}\n")
            f.write(f"  总高度范围: {self.workspace_config.get('total_height_range', 'N/A')}\n")
            f.write(f"  最大极坐标半径: {self.workspace_config.get('max_polar_radius', 'N/A')}\n")
            f.write(f"  安全裕度: {self.workspace_config.get('safety_margin', 'N/A')}\n")
            f.write(f"  软限制启用: {self.workspace_config.get('soft_limits_enabled', True)}\n\n")
            
            # 详细配置
            f.write("详细配置:\n")
            f.write("-" * 80 + "\n")
            for i, interval in enumerate(self.workspace_intervals):
                height_range = interval['height_range']
                polar_radius = interval['polar_radius']
                angle_range = interval['angle_range']
                
                f.write(f"区间 {i+1:2d}: Z={height_range[0]:6.3f}~{height_range[1]:6.3f}m, "
                       f"R={polar_radius:.3f}m, "
                       f"角度={np.degrees(angle_range[0]):6.1f}°~{np.degrees(angle_range[1]):6.1f}°\n")
            
            f.write("-" * 80 + "\n")
        
        print(f"分析报告已保存: {report_file}")
    
    def print_config_summary(self):
        """打印配置摘要"""
        print("\n" + "="*60)
        print("工作空间配置摘要:")
        print("="*60)
        
        for i, interval in enumerate(self.workspace_intervals):
            height_range = interval['height_range']
            polar_radius = interval['polar_radius']
            angle_range = interval['angle_range']
            
            print(f"区间 {i+1:2d}: Z={height_range[0]:6.3f}~{height_range[1]:6.3f}m, "
                    f"R={polar_radius:.3f}m, "
                    f"角度={np.degrees(angle_range[0]):6.1f}°~{np.degrees(angle_range[1]):6.1f}°")
        
        print("="*60)
    
    def run_visualization(self, angle_resolution=36, height_resolution=5):
        """运行完整的可视化"""
        print("=== Alicia Duo 机械臂工作空间配置可视化 ===")
        
        # 打印配置摘要
        self.print_config_summary()
        
        # 生成工作空间点云
        workspace_points, excluded_points = self.generate_workspace_points(angle_resolution, height_resolution)
        
        # 分析边界
        bounds_info = self.analyze_workspace_bounds(workspace_points, excluded_points)
        
        # 创建3D可视化
        self.create_3d_visualization(workspace_points, excluded_points)
        
        # 创建高度剖面图
        self.create_height_profile_plot()
        
        print("\n可视化完成!")
        return workspace_points, bounds_info

def main():
    """主函数"""
    # 获取脚本所在目录
    script_dir = os.path.dirname(os.path.abspath(__file__))
    
    # 配置文件路径
    config_file = os.path.abspath(os.path.join(script_dir, '../config/workspace_config.yaml'))
    
    # 检查配置文件是否存在
    if not os.path.exists(config_file):
        print(f"错误: 配置文件不存在: {config_file}")
        print("请确保 workspace_config.yaml 文件在脚本同一目录下")
        return
    
    # 创建输出目录
    output_dir = create_output_directory(script_dir)
    
    print(f"使用配置文件: {config_file}")
    print(f"输出目录: {output_dir}")
    
    # 让用户选择分辨率
    print("\n请选择可视化分辨率:")
    print("1. 低分辨率 (快速预览)")
    print("2. 中分辨率 (标准显示)")
    print("3. 高分辨率 (详细显示)")
    
    choice = input("请输入选择 (1/2/3) [默认:2]: ").strip()
    
    if choice == '1':
        angle_resolution = 18
        height_resolution = 3
    elif choice == '3':
        angle_resolution = 72
        height_resolution = 10
    else:
        angle_resolution = 36
        height_resolution = 5
    
    print(f"\n选择参数:")
    print(f"角度分辨率: {angle_resolution} 点/圆周")
    print(f"高度分辨率: {height_resolution} 层/区间")
    
    # 创建可视化器并运行
    try:
        visualizer = WorkspaceConfigVisualizer(config_file, output_dir)
        workspace_points, bounds_info = visualizer.run_visualization(angle_resolution, height_resolution)
        
        print("\n所有可视化结果已保存到目录:", output_dir)
        print("包括:")
        print("1. 3D可视化图像 (workspace_config_3d_visualization.png)")
        print("2. 高度-半径剖面图 (workspace_config_height_profile.png)")
        print("3. 分析报告 (workspace_config_analysis_report.txt)")
        
    except KeyboardInterrupt:
        print("\n\n可视化被用户中断")
    except Exception as e:
        print(f"可视化过程中出现错误: {str(e)}")

if __name__ == "__main__":
    main()
