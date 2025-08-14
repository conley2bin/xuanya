#!/bin/bash
source /opt/ros/humble/setup.bash

cd /workspace/xuanya && \
python3 chassis_related/graspable_chassis_stop.py && \
python3 auto_grasp.py