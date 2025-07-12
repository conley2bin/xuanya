#!/usr/bin/env python3
# coding=utf-8

"""
机械臂工作空间分析工具
分析和可视化 Alicia Duo 机械臂的完整工作空间
"""

import os
import numpy as np
import matplotlib.pyplot as plt
import time

# 设置matplotlib支持中文显示
plt.rcParams['font.sans-serif'] = ['SimHei', 'DejaVu Sans', 'Arial Unicode MS', 'Microsoft YaHei']
plt.rcParams['axes.unicode_minus'] = False

# 如果上面的字体不可用，尝试系统默认字体
try:
    import matplotlib.font_manager as fm
    # 尝试找到系统中的中文字体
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

from alicia_duo_sdk.controller import ArmController

# 创建保存目录
def create_output_directory():
    """创建输出目录"""
    script_dir = os.path.dirname(os.path.abspath(__file__))
    output_dir = os.path.join(script_dir, 'workspace_show')
    
    # 如果目录不存在，创建它
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)
        print(f"创建输出目录: {output_dir}")
    else:
        print(f"使用输出目录: {output_dir}")
    
    return output_dir

def draw_boundary_lines(ax, max_radius):
    """绘制±120度边界线"""
    # 绘制±120度边界线
    boundary_angles = [-2*np.pi/3, 2*np.pi/3]  # -120°, 120°
    for i, angle in enumerate(boundary_angles):
        x_line = [0, max_radius * np.cos(angle)]
        y_line = [0, max_radius * np.sin(angle)]
        label = '±120°边界' if i == 0 else ''
        ax.plot(x_line, y_line, 'r--', alpha=0.7, linewidth=2, label=label)

class WorkspaceAnalyzer:
    def __init__(self):
        self.controller = ArmController()
        
        # 创建输出目录
        self.output_dir = create_output_directory()
        
        # 关节限制 (弧度)
        self.joint_limits = [
            (-2.16, 2.16),   # Joint 1: ±123.7°
            (-3.14, 3.14),   # Joint 2: ±180°
            (-3.14, 3.14),   # Joint 3: ±180°
            (-3.14, 3.14),   # Joint 4: ±180°
            (-3.14, 3.14),   # Joint 5: ±180°
            (-3.14, 3.14)    # Joint 6: ±180°
        ]
        
        # 文本标签
        self.labels = {
            'calculating': '正在计算工作空间...',
            'progress': '进度',
            'completed': '计算完成!',
            'valid_configs': '有效配置数量',
            'analysis_title': '工作空间分析结果',
            'x_range': 'X轴范围',
            'y_range': 'Y轴范围',
            'z_range': 'Z轴范围',
            'span': '跨度',
            'center': '工作空间中心',
            'reach_radius': '水平到达半径',
            'volume': '近似工作空间体积',
            'cubic_meters': '立方米',
            'workspace_3d': 'Alicia Duo 机械臂工作空间 - 3D视图',
            'workspace_label': '工作空间',
            'base_label': '基座',
            'xy_projection': 'XY平面投影 (俯视图)',
            'xz_projection': 'XZ平面投影 (侧视图)',
            'yz_projection': 'YZ平面投影 (正视图)',
            'slice_analysis': '不同高度的工作空间切片分析',
            'height': '高度',
            'generating_3d': '正在生成3D可视化...',
            'saved_image': '工作空间图像已保存为',
            'slice_saved': '工作空间切片已保存为'
        }
    
    def generate_workspace_points(self, angle_step_deg=10):
        """
        以角度步长生成工作空间点云
        
        Args:
            angle_step_deg: 角度步长（度），默认10度
        """
        angle_step_rad = np.radians(angle_step_deg)
        
        # 为每个关节生成角度序列
        joint_angles_sequences = []
        total_combinations = 1
        
        for i, (min_angle, max_angle) in enumerate(self.joint_limits):
            # 生成角度序列
            angles = np.arange(min_angle, max_angle + angle_step_rad, angle_step_rad)
            # 确保不超过关节限制
            angles = angles[angles <= max_angle]
            joint_angles_sequences.append(angles)
            total_combinations *= len(angles)
            
            print(f"关节 {i+1}: {len(angles)} 个角度点 ({np.degrees(min_angle):.1f}° 到 {np.degrees(max_angle):.1f}°, 步长 {angle_step_deg}°)")
        
        print(f"\n角度步长: {angle_step_deg}°")
        print(f"总计算量: {total_combinations:,} 个关节配置")
        print(self.labels['calculating'])
        
        workspace_points = []
        
        start_time = time.time()
        count = 0
        
        # 使用嵌套循环遍历所有关节角度组合
        for j1 in joint_angles_sequences[0]:
            for j2 in joint_angles_sequences[1]:
                for j3 in joint_angles_sequences[2]:
                    for j4 in joint_angles_sequences[3]:
                        for j5 in joint_angles_sequences[4]:
                            for j6 in joint_angles_sequences[5]:
                                
                                joint_angles = [j1, j2, j3, j4, j5, j6]
                                count += 1
                                
                                # 显示进度
                                if count % 10000 == 0:
                                    progress = (count / total_combinations) * 100
                                    elapsed = time.time() - start_time
                                    print(f"{self.labels['progress']}: {progress:.1f}% ({count:,}/{total_combinations:,}) - 耗时: {elapsed:.1f}s")
                                
                                try:
                                    # 计算正向运动学
                                    pos, quat, rpy = self.controller.forward_kinematics_alicia_duo(joint_angles)
                                    workspace_points.append(pos)
                                except Exception as e:
                                    continue
        
        elapsed_time = time.time() - start_time
        print(f"{self.labels['completed']} 耗时: {elapsed_time:.1f}s")
        print(f"{self.labels['valid_configs']}: {len(workspace_points):,}")
        
        return np.array(workspace_points)
    
    def analyze_workspace_bounds(self, workspace_points):
        """分析工作空间边界"""
        if len(workspace_points) == 0:
            print("没有有效的工作空间点")
            return None
        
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
        
        print("\n" + "="*50)
        print(f"{self.labels['analysis_title']}:")
        print("="*50)
        print(f"{self.labels['x_range']}: {x_min:.3f} ~ {x_max:.3f} 米 ({self.labels['span']}: {x_max-x_min:.3f}米)")
        print(f"{self.labels['y_range']}: {y_min:.3f} ~ {y_max:.3f} 米 ({self.labels['span']}: {y_max-y_min:.3f}米)")
        print(f"{self.labels['z_range']}: {z_min:.3f} ~ {z_max:.3f} 米 ({self.labels['span']}: {z_max-z_min:.3f}米)")
        print(f"{self.labels['center']}: ({center_x:.3f}, {center_y:.3f}, {center_z:.3f})")
        print(f"{self.labels['reach_radius']}: {reach_radius_min:.3f} ~ {reach_radius_max:.3f} 米")
        print(f"{self.labels['volume']}: {volume:.6f} {self.labels['cubic_meters']}")
        print("="*50)
        
        return {
            'bounds': {'x': (x_min, x_max), 'y': (y_min, y_max), 'z': (z_min, z_max)},
            'center': (center_x, center_y, center_z),
            'reach_radius': (reach_radius_min, reach_radius_max),
            'volume': volume
        }
    
    def save_workspace_3d_plots(self, workspace_points):
        """保存3D可视化图像（不显示）"""
        if len(workspace_points) == 0:
            print("没有工作空间点可以可视化")
            return
        
        print("正在生成并保存3D可视化图像...")
        
        # 设置matplotlib为非交互模式
        plt.ioff()
        
        # 创建3D图形
        fig = plt.figure(figsize=(15, 12))
        
        # 主要3D视图
        ax1 = fig.add_subplot(2, 2, 1, projection='3d')
        
        # 绘制工作空间点云
        ax1.scatter(workspace_points[:, 0], workspace_points[:, 1], workspace_points[:, 2], 
                    alpha=0.3, s=0.5, c='blue', label=self.labels['workspace_label'])
        
        # 绘制坐标轴原点
        ax1.scatter([0], [0], [0], c='red', s=100, marker='o', label=self.labels['base_label'])
        
        ax1.set_xlabel('X (m)')
        ax1.set_ylabel('Y (m)')
        ax1.set_zlabel('Z (m)')
        ax1.set_title(self.labels['workspace_3d'])
        ax1.legend()
        
        # XY平面投影
        ax2 = fig.add_subplot(2, 2, 2)
        ax2.scatter(workspace_points[:, 0], workspace_points[:, 1], alpha=0.3, s=0.5, c='blue')
        ax2.scatter([0], [0], c='red', s=100, marker='o')
        
        # 在XY投影中绘制边界线
        max_radius = np.sqrt(workspace_points[:, 0]**2 + workspace_points[:, 1]**2).max()
        draw_boundary_lines(ax2, max_radius)
        
        ax2.set_xlabel('X (m)')
        ax2.set_ylabel('Y (m)')
        ax2.set_title(self.labels['xy_projection'])
        ax2.grid(True, alpha=0.3)
        ax2.set_aspect('equal')
        ax2.legend()
        
        # XZ平面投影
        ax3 = fig.add_subplot(2, 2, 3)
        ax3.scatter(workspace_points[:, 0], workspace_points[:, 2], alpha=0.3, s=0.5, c='blue')
        ax3.scatter([0], [0], c='red', s=100, marker='o')
        ax3.set_xlabel('X (m)')
        ax3.set_ylabel('Z (m)')
        ax3.set_title(self.labels['xz_projection'])
        ax3.grid(True, alpha=0.3)
        
        # YZ平面投影
        ax4 = fig.add_subplot(2, 2, 4)
        ax4.scatter(workspace_points[:, 1], workspace_points[:, 2], alpha=0.3, s=0.5, c='blue')
        ax4.scatter([0], [0], c='red', s=100, marker='o')
        ax4.set_xlabel('Y (m)')
        ax4.set_ylabel('Z (m)')
        ax4.set_title(self.labels['yz_projection'])
        ax4.grid(True, alpha=0.3)
        
        plt.tight_layout()
        
        # 保存到指定目录
        output_file = os.path.join(self.output_dir, 'alicia_duo_workspace.png')
        plt.savefig(output_file, dpi=300, bbox_inches='tight')
        print(f"{self.labels['saved_image']}: {output_file}")
        
        # 关闭图形以释放内存
        plt.close(fig)
        
        # 恢复交互模式
        plt.ion()
    
    def save_workspace_slices(self, workspace_points, num_slices=20):
        """保存不同高度的工作空间切片分析图像（不显示）"""
        if len(workspace_points) == 0:
            return
        
        z_min, z_max = workspace_points[:, 2].min(), workspace_points[:, 2].max()
        z_levels = np.linspace(z_min, z_max, num_slices)
        
        print(f"\n{self.labels['slice_analysis']} (共{num_slices}片):")
        print("-" * 80)
        
        # 设置matplotlib为非交互模式
        plt.ioff()
        
        # 计算子图布局
        cols = 5  # 每行显示5个切片
        rows = (num_slices + cols - 1) // cols  # 向上取整
        
        fig, axes = plt.subplots(rows, cols, figsize=(25, 5 * rows))
        
        # 确保axes是二维数组
        if rows == 1:
            axes = axes.reshape(1, -1)
        elif cols == 1:
            axes = axes.reshape(-1, 1)
        
        slice_info = []
        
        for i, z_level in enumerate(z_levels):
            row = i // cols
            col = i % cols
            
            # 找到接近这个高度的点
            tolerance = (z_max - z_min) / (num_slices * 1.5)
            mask = np.abs(workspace_points[:, 2] - z_level) < tolerance
            slice_points = workspace_points[mask]
            
            ax = axes[row, col]
            
            if len(slice_points) > 0:
                xy_points = slice_points[:, [0, 1]]  # 只取xy坐标
                
                # 计算基本信息
                x_range = slice_points[:, 0].max() - slice_points[:, 0].min()
                y_range = slice_points[:, 1].max() - slice_points[:, 1].min()
                reach_radius = np.sqrt(slice_points[:, 0]**2 + slice_points[:, 1]**2).max()
                
                # 存储切片信息
                slice_info.append({
                    'z_level': z_level,
                    'x_range': x_range,
                    'y_range': y_range,
                    'reach_radius': reach_radius,
                    'point_count': len(slice_points)
                })
                
                # 打印信息
                print(f"{self.labels['height']} {z_level:.3f}m: X{self.labels['span']}={x_range:.3f}m, Y{self.labels['span']}={y_range:.3f}m, "
                        f"到达半径={reach_radius:.3f}m, 点数={len(slice_points):,}")
                
                # 绘制切片
                ax.scatter(xy_points[:, 0], xy_points[:, 1], alpha=0.6, s=2, c='blue')
                ax.scatter([0], [0], c='red', s=50, marker='o')
                
                # 绘制±120度边界线
                if reach_radius > 0:
                    draw_boundary_lines(ax, reach_radius)
                
                ax.set_xlabel('X (m)')
                ax.set_ylabel('Y (m)')
                ax.set_title(f'Z={z_level:.3f}m\n点数={len(slice_points):,}')
                ax.grid(True, alpha=0.3)
                ax.set_aspect('equal')
                
                # 设置轴范围
                max_range = reach_radius * 1.2 if reach_radius > 0 else 0.5
                ax.set_xlim(-max_range, max_range)
                ax.set_ylim(-max_range, max_range)
                
                # 添加图例
                ax.legend(loc='upper right', fontsize=6)
            else:
                # 如果没有点，显示空白但保持子图
                ax.text(0.5, 0.5, f'Z={z_level:.3f}m\n无数据点', 
                        transform=ax.transAxes, ha='center', va='center', fontsize=10)
                ax.set_xlabel('X (m)')
                ax.set_ylabel('Y (m)')
                ax.grid(True, alpha=0.3)
                ax.set_xlim(-0.5, 0.5)
                ax.set_ylim(-0.5, 0.5)
        
        # 隐藏多余的子图
        for i in range(num_slices, rows * cols):
            row = i // cols
            col = i % cols
            axes[row, col].set_visible(False)
        
        plt.tight_layout()
        
        # 保存到指定目录
        output_file = os.path.join(self.output_dir, f'alicia_duo_workspace_slices_{num_slices}.png')
        plt.savefig(output_file, dpi=300, bbox_inches='tight')
        print(f"{self.labels['slice_saved']}: {output_file}")
        
        # 关闭图形以释放内存
        plt.close(fig)
        
        # 恢复交互模式
        plt.ion()
        
        # 保存切片信息到文件
        self.save_slice_info(slice_info)
        
        return slice_info
    
    def save_slice_info(self, slice_info):
        """保存切片信息到文件"""
        info_file = os.path.join(self.output_dir, 'workspace_slice_info.txt')
        
        with open(info_file, 'w', encoding='utf-8') as f:
            f.write("Alicia Duo 机械臂工作空间切片分析报告\n")
            f.write("="*60 + "\n\n")
            f.write("说明: 分析不同高度的工作空间切片\n")
            f.write("边界线标识: ±120°边界线\n\n")
            
            for i, info in enumerate(slice_info):
                f.write(f"切片 {i+1}:\n")
                f.write(f"  高度: {info['z_level']:.4f} m\n")
                f.write(f"  X范围: {info['x_range']:.4f} m\n")
                f.write(f"  Y范围: {info['y_range']:.4f} m\n")
                f.write(f"  最大到达半径: {info['reach_radius']:.4f} m\n")
                f.write(f"  点数量: {info['point_count']:,}\n")
                f.write("-" * 40 + "\n")
        
        print(f"切片信息已保存到: {info_file}")
    
    def run_complete_analysis(self, angle_step_deg=10, num_slices=20):
        """运行完整的工作空间分析"""
        print("开始 Alicia Duo 机械臂工作空间分析")
        print("="*60)
        
        # 1. 生成工作空间点
        workspace_points = self.generate_workspace_points(angle_step_deg)
        
        if len(workspace_points) == 0:
            print("错误: 没有生成有效的工作空间点")
            return
        
        # 2. 分析边界
        bounds_info = self.analyze_workspace_bounds(workspace_points)
        
        # 3. 保存3D可视化图像
        print("\n正在保存3D可视化图像...")
        self.save_workspace_3d_plots(workspace_points)
        
        # 4. 保存切片分析图像
        print("\n正在保存切片分析图像...")
        slice_info = self.save_workspace_slices(workspace_points, num_slices)
        
        print("\n工作空间分析完成!")
        print(f"所有结果已保存到目录: {self.output_dir}")
        
        return workspace_points, bounds_info, slice_info

def main():
    """主函数"""
    print("=== Alicia Duo 机械臂工作空间分析工具 ===")
    
    # 让用户选择角度步长
    print("\n请选择角度步长:")
    print("1. 快速分析 (30°步长)")
    print("2. 标准分析 (25°步长)")
    print("3. 详细分析 (20°步长)")
    print("4. 自定义步长")
    
    choice = input("请输入选择 (1/2/3/4) [默认:1]: ").strip()
    
    if choice == '1':
        angle_step_deg = 30
    elif choice == '2':
        angle_step_deg = 25
    elif choice == '3':
        angle_step_deg = 20
    elif choice == '4':
        try:
            angle_step_deg = float(input("请输入角度步长 (20-30度): "))
            angle_step_deg = max(20, min(30, angle_step_deg))
        except ValueError:
            angle_step_deg = 30
    else:
        angle_step_deg = 30
    
    # 让用户选择切片数量
    slice_choice = input("\n请输入切片数量 (10-100) [默认:20]: ").strip()
    try:
        num_slices = int(slice_choice) if slice_choice else 20
        num_slices = max(10, min(100, num_slices))
    except ValueError:
        num_slices = 20
    
    print(f"\n选择参数:")
    print(f"角度步长: {angle_step_deg}°")
    print(f"切片数量: {num_slices}")
    print("边界线标识: ±120°边界线")
    
    # 估算计算时间
    estimated_combinations = 1
    joint_ranges = [247.4, 360, 360, 360, 360, 360]  # 每个关节的角度范围（度）
    for range_deg in joint_ranges:
        estimated_combinations *= int(range_deg / angle_step_deg) + 1
    
    print(f"\n预估计算量: {estimated_combinations:,} 个关节配置")
    if estimated_combinations > 1000000:
        print("警告: 计算量较大，可能需要较长时间")
    
    confirm = input("\n是否继续? (y/n) [默认:y]: ").strip().lower()
    if confirm == 'n':
        print("已取消分析")
        return
    
    # 创建分析器并运行分析
    analyzer = WorkspaceAnalyzer()
    
    try:
        workspace_points, bounds_info, slice_info = analyzer.run_complete_analysis(angle_step_deg, num_slices)
        
        print("\n所有分析结果已保存，包括:")
        print("1. 3D可视化图像 (alicia_duo_workspace.png)")
        print("2. 切片分析图像 (alicia_duo_workspace_slices_*.png)")
        print("3. 切片分析报告 (workspace_slice_info.txt)")
            
    except KeyboardInterrupt:
        print("\n\n分析被用户中断")
    except Exception as e:
        print(f"分析过程中出现错误: {str(e)}")

if __name__ == "__main__":
    main()
