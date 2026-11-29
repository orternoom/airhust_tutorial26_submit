# AirHUST 2026 梯队培训 · 第三次验收代码

第三、四关选择了**视觉**方向。

## 目录

```
L1/airhust_tutorial26_ros_basics/     第一关：环境搭建与基础 ROS 通信
└── src/drone_bringup/                修 package.xml 依赖、CMakeLists 补 flight_node、飞行逻辑

L2/airhust_tutorial26_template/       第二关：读懂 template 并实现绕圈
└── src/template/                     mission_pos_cruise / circle.cpp / circle.yaml

L3_L4/airhust_tutorial26_vision_lab/    第三、四关共用
      ├── lab_vision_sim_task3/         第三关五个练习：颜色 / 二维码 / AprilTag / OCR / YOLO
      ├── lab_vision_sim_task4/         第四关仿真场景：launch、world、靶标模型
      └── task/                         第四关自写的包：C++ 飞行主控 + Python 识别服务

notes/                                学习笔记
```

## 各关做了什么

**第一关**：补 `package.xml` 里的 `geometry_msgs`、`std_msgs` 依赖；`CMakeLists.txt` 加 `find_package(drone_backend)` 与 `add_executable(flight_node ...)`；`flight_node.cpp` 改为 20 Hz 心跳、起飞到 1.5 m、障碍距离 < 0.5 m 触发降落。

**第二关**：`circle.cpp` 用离散航点法绕圈，半径 / 航点数量 / 方向 / 圈数写在 `config/circle.yaml`；到达判断沿用 `mission_pos_cruise()` 的三轴误差 + yaw 误差。

**第三关**：`lab_vision_sim_task3/scripts/` 下五个脚本全部补全，用给定素材跑出识别结果；结果图在 `lab_vision_sim_task3/output/`

**第四关**：`src/task/` 里是自写包，四个任务各一套 C++ + Python：

- `taskN.cpp`：起飞 → 平飞 → 到目标点 → 悬停 → 调识别服务 → 打印结果 → 降落；
- `taskN_xxx.py`：订阅 `/usb_cam/image_raw` 存帧，提供 `std_srvs/Trigger` 服务做识别；
- 每个任务单独一份 yaml（识别高度、悬停时长、重试次数等）。

## 运行方式

第一关：

```bash
cd L1/airhust_tutorial26_ros_basics
catkin_make && source devel/setup.bash
roslaunch drone_bringup mission.launch
```

第二关：

```bash
cd L2/airhust_tutorial26_template
catkin_make && source devel/setup.bash
rosparam load src/template/config/circle.yaml
rosrun template circle
```

第三关（离线图片）：

```bash
cd L3_L4/airhust_tutorial26_vision_lab/src/lab_vision_sim_task3/scripts
python3 01_color_detect.py
```

第四关（以颜色任务为例）：

```bash
cd L3_L4/airhust_tutorial26_vision_lab
catkin_make && source devel/setup.bash

# task2 / task3 / task4 换成 task2cpp.launch / task3cpp.launch / task4cpp.launch
# launch 里已经同时起了 Python 识别节点和 C++ 飞行节点，不用另开终端
roslaunch task task1cpp.launch
```