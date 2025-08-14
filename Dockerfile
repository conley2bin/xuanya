# 使用ROS2 Humble作为基础镜像
FROM ros:humble

# 设置Debian非交互式安装
ENV DEBIAN_FRONTEND=noninteractive

# 刷新ROS2 GPG密钥并安装基本工具
RUN apt-get update && apt-get install -y curl \
    && curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - \
    && apt-get update \
    && rm -rf /var/lib/apt/lists/*

# 安装系统依赖
RUN apt-get update && apt-get install -y --no-install-recommends \
    # Python开发环境
    python3-pip \
    python3-dev \
    python3-setuptools \
    python3-wheel \
    # ROS2相关包
    ros-humble-std-msgs \
    ros-humble-geometry-msgs \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf2-msgs \
    ros-humble-rosbag2 \
    ros-humble-rosbag2-storage-default-plugins \
    ros-humble-rosbag2-transport \
    ros-humble-tf2-tools \
    # 系统库
    libeigen3-dev \
    libxcb1 \
    # 串口通信支持
    udev \
    # 清理
    && rm -rf /var/lib/apt/lists/*

# 安装Python依赖包
RUN pip3 install --no-cache-dir \
    # 数值计算
    numpy==2.2.6 \
    scipy==1.15.3 \
    # 绘图
    matplotlib==3.10.3 \
    contourpy==1.3.2 \
    cycler==0.12.1 \
    fonttools==4.59.0 \
    kiwisolver==1.4.8 \
    packaging==25.0 \
    pillow==11.3.0 \
    pyparsing==3.2.3 \
    # 数据处理
    pyyaml==6.0.2 \
    python-dateutil==2.9.0.post0 \
    six==1.17.0 \
    # 串口通信
    pyserial==3.5

# 强制缓存失效点（用于开发时重新复制文件）
ARG CACHEBUST=1

# 设置工作目录
WORKDIR /workspace

# 复制Alicia_duo_sdk项目（需要存在于上级目录，即和xuanya项目同级目录下）
COPY ../Alicia_duo_sdk* /workspace/Alicia_duo_sdk/

# 复制xuanya项目文件到容器中
COPY . /workspace/xuanya

# 确保Alicia_duo_sdk在Python路径中可用
ENV PYTHONPATH="/workspace:${PYTHONPATH}"

# 确保所有Python和Shell脚本都有执行权限
RUN find /workspace -name "*.py" -exec chmod +x {} \; && \
    find /workspace -name "*.sh" -exec chmod +x {} \;

# 添加ROS2环境和Alicia_duo_sdk路径设置到bashrc
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "export PYTHONPATH=/workspace:\${PYTHONPATH}" >> /root/.bashrc

# 设置入口点
ENTRYPOINT ["/workspace/xuanya/entrypoint.sh"]
