# ROS 2 项目结构说明

本文面向熟悉 ROS 2、但不了解本项目的开发者。目标是在 30 分钟内建立三件事：包怎么分层、数据怎么流动、改动应该落在哪里。

文中的结论都标注了证据来源。凡是从代码推断、而非运行验证得到的内容，都注明"未实测"。

---

## 1. 工作空间概览

### 1.1 发行版与工具链

这是 ROS 2 工作空间，构建工具是 `colcon`，入口脚本见 [command](../command)。全仓使用 `package format="3"`、`rclpy`、`launch`/`launch_ros`、`rosidl_default_generators`，没有任何 `catkin`、`rospy`、`roscpp` 或 format 1/2 的 `package.xml`。

发行版没有显式声明。最强证据指向 **Jazzy**：`interfaces` 和 `ros_robot_controller_msgs` 的 `CMakeLists.txt` 带有 `if(POLICY CMP0148)`，而 CMP0148 是 CMake 3.27 才引入的策略，Jazzy 基于 Ubuntu 24.04（CMake 3.28），其 `ros2 pkg create` 模板会生成这段保护；Humble 的模板没有。反证是 `large_models_msgs/CMakeLists.txt` 缺这段，说明三个接口包不是同一批工具生成的。结论：**大概率 Jazzy，未在设备上实测**。上线前用 `printenv ROS_DISTRO` 确认。

### 1.2 包数量与类型分布

`src/` 下 17 个功能包，构建类型分布为 3 个 `ament_cmake`、14 个 `ament_python`。

| 类型 | 数量 | 包 |
|---|---|---|
| 接口包（仅 msg/srv） | 3 | `interfaces`、`ros_robot_controller_msgs`、`large_models_msgs` |
| 基础库 | 1 | `sdk` |
| 驱动 / 硬件抽象 | 3 | `ros_robot_controller`、`controller`、`peripherals` |
| 功能包 | 5 | `app`、`example`、`large_models`、`yolov5_ros2`、`multi` |
| 标定 | 1 | `calibration` |
| 启动包 | 2 | `slam`、`navigation` |
| 整机编排 | 1 | `bringup` |
| 描述包 | 1 | `mentorpi_description` |

全仓 `.action` 文件数为 0，不存在自定义 Action。节点间协作只用 topic 和 service。

### 1.3 包依赖 DAG

依赖边来自三类证据：Python import、launch 中的 `get_package_share_directory` / `package=`、CMakeLists 的 `find_package`。`package.xml` 基本是空模板，不能作为依据。

```mermaid
graph LR
    sdk[sdk<br/>基础库]
    ifc[interfaces]
    rrmsg[ros_robot_controller_msgs]
    lmmsg[large_models_msgs]

    rrc[ros_robot_controller] --> rrmsg
    ctrl[controller] --> rrmsg
    ctrl --> rrc
    ctrl --> desc[mentorpi_description]
    periph[peripherals] --> rrmsg
    periph --> sdk

    app[app] --> ifc
    app --> rrmsg
    app --> lmmsg
    app --> sdk
    ex[example] --> ifc
    ex --> rrmsg
    ex --> sdk
    lm[large_models] --> ifc
    lm --> rrmsg
    lm --> lmmsg
    lm --> sdk
    yolo[yolov5_ros2] --> ifc
    yolo --> sdk
    multi[multi] --> rrmsg
    multi --> sdk

    slam[slam] --> ctrl
    slam --> periph
    nav[navigation] --> slam
    bringup[bringup] --> ctrl
    bringup --> app
    bringup --> periph
```

分层示意见图 1-1。生图结果只表达分层，箭头不代表精确依赖，精确边以表 1-1 为准。

![](diagrams/gpt-image-2.6-20261203-104200-01-01.png)

图 1-1 包依赖分层示意图

表 1-1 包依赖边（消费方 → 提供方）

| 消费包 | 依赖包 | 证据类型 |
|---|---|---|
| `app` | `interfaces`、`ros_robot_controller_msgs`、`large_models_msgs`、`sdk` | Python import |
| `example` | `interfaces`、`ros_robot_controller_msgs`、`sdk`；`servo_controller`、`kinematics` 等缺失 | Python import |
| `large_models` | `interfaces`、`ros_robot_controller_msgs`、`large_models_msgs`、`sdk` | Python import |
| `yolov5_ros2` | `interfaces`、`sdk` | Python import |
| `multi` | `ros_robot_controller_msgs`、`sdk` | Python import |
| `peripherals` | `ros_robot_controller_msgs`、`sdk` | Python import |
| `bringup` | `ros_robot_controller_msgs` | Python import |
| `controller` | `ros_robot_controller_msgs` | Python import |
| `ros_robot_controller` | `ros_robot_controller_msgs` | Python import |
| `controller` | `ros_robot_controller`、`mentorpi_description`、`peripherals` | launch include |
| `bringup` | `controller`、`app`、`peripherals` | launch include |
| `slam` | `controller`、`peripherals` | launch include |
| `navigation` | `slam` | launch include |
| `calibration` | 无包内依赖（仅 `tf2_ros`、`geometry_msgs`） | Python import |

没有循环依赖。最长链路是 `navigation → slam → controller → ros_robot_controller → ros_robot_controller_msgs`，共五层。

两处断链需要知道：

`example` 的 8 处 import 指向工作空间外的 `servo_controller`、`servo_controller_msgs`、`kinematics`、`kinematics_msgs`，见 [finger_control.py:15-23](src/example/example/hand_trajectory/finger_control.py#L15-L23)。这四个包不在仓库里，`colcon build` 不报错，但运行到 `color_sorting`、`hand_trajectory`、`hand_gesture_control` 会 ImportError。

`sdk` 被 6 个包共 26 个文件 import，但没有任何 `package.xml` 声明它，依赖 `install/setup.bash` 把 site-packages 拼进同一个 `sys.path`。

---

## 2. 包清单与职责

职责依据 `setup.py` 的 `console_scripts` 与源码 import，不依据目录名。

| 包名 | 构建类型 | 职责 | 关键节点 / 接口 |
|---|---|---|---|
| `interfaces` | ament_cmake | 视觉算法的消息与服务：色块检测、目标框、ROI、位姿 | 11 msg（`ColorDetect`、`ColorInfo`、`ROI`、`ObjectInfo`、`Pose2D` 等）；13 srv（`SetColorDetectParam`、`SetLineROI`、`SetPose` 等） |
| `ros_robot_controller_msgs` | ament_cmake | 下位机硬件接口 | 18 msg（`MotorsState`、`ServosPosition`、`Imu` 相关、`RGBStates` 等）；2 srv（`GetBusServoState`、`GetPWMServoState`） |
| `large_models_msgs` | ament_cmake | 大模型交互接口 | `AgentResult`、`Transport`；`SetModel`、`SetContent`、`SetInt32`、`SetBox`、`SetString`、`SetTransportObject` |
| `sdk` | ament_python | 纯 Python 工具库，无节点 | `pid.py`、`fps.py`、`common.py`、`led.py`、`yaml_handle.py` |
| `ros_robot_controller` | ament_python | MCU 串口驱动：电机、PWM 舵机、总线舵机、IMU、按键、RGB、OLED、蜂鸣器 | `ros_robot_controller`；内置 `ros_robot_controller_sdk.py`；`99-ttyACM0.rules` |
| `controller` | ament_python | 轮式里程计、麦轮/阿克曼运动学、初始位姿、EKF 融合编排 | `odom_publisher`、`init_pose`；`mecanum.py`、`ackermann.py` |
| `peripherals` | ament_python | 传感器接入与手柄/键盘控制 | `joystick_control`、`teleop_key_control`、`tf_broadcaster_imu`；雷达/相机 launch、6 套 udev 规则 |
| `app` | ament_python | 产品化应用：雷达避障/跟随/警卫、巡线、目标跟踪、AR、手势 | `lidar_controller`（节点名 `lidar_app`）、`line_following`、`object_tracking`、`ar_app`、`hand_gesture`、`hand_trajectory` |
| `example` | ament_python | 教学示例合集，25 个声明入口、14 个有源码 | `color_detect`、`color_sorting`、`color_track`、`body_control`、`body_track`、`fall_down_detect`、`hand_detect`、`hand_track`、`hand_trajectory`、`finger_control`、`self_driving`、`yolov5_node` |
| `large_models` | ament_python | 语音识别、TTS、LLM/VLM 决策与工具调用 | `vocal_detect`、`agent_process`、`tts_node`、`function_call`、`llm_control_move`、`vllm_with_camera`、`vllm_track`、`vllm_navigation`、`navigation_controller`；内置 `speech_pkg` |
| `yolov5_ros2` | ament_python | YOLOv5 目标检测 | `yolo_detect`；`config/` 携带 4 个 `.pt` 权重 |
| `multi` | ament_python | 多机编队 | `formation_update`、`tf_listen`、`slave_tf_listener`、`costmap_publish`；`set_odom`、`tf_follower` 有源码未注册 |
| `calibration` | ament_python | 线速度/角速度标定 | `calibrate_linear`、`calibrate_angular` |
| `slam` | ament_python | 2D/3D 建图启动、地图存储 | `map_save`；`launch/`、`config/slam.yaml`、`maps/map_01.*` |
| `navigation` | ament_python | Nav2 启动与参数，无自有节点 | `launch/navigation.launch.py`、`config/nav2_params.yaml`、TEB/DWB 控制器 YAML |
| `bringup` | ament_python | 整机启动编排与开机自检 | `startup_check`；`launch/bringup.launch.py` |
| `mentorpi_description` | ament_python | URDF/xacro、mesh、rviz 配置 | 7 个 xacro、3 组 mesh、`rviz/view.rviz` |

两个命名陷阱：`driver/controller` 的包名是 `controller`，不是 `driver_controller`；`app/lidar_controller.py` 的节点名是 `lidar_app`，不是 `lidar_controller`。

---

## 3. 通信拓扑

![](diagrams/gpt-image-2.6-20261203-103512-01-01.png)

图 3-0 系统分层与主链路总览。生图模型产出，只表达分层，精确连边以本章表格为准。

### 3.1 底盘与里程计

| 话题 | 类型 | 发布者 | 订阅者 | QoS |
|---|---|---|---|---|
| `/controller/cmd_vel` | `geometry_msgs/Twist` | `lidar_app`、`line_following`、`object_tracking`、`hand_gesture`、`joystick_control`、`teleop_control`、`calibrate_*`、`function_call`、`llm_*`、`vllm_track`（共 21 个声明） | `odom_publisher` | 1, Reliable |
| `/odom_raw` | `nav_msgs/Odometry` | `odom_publisher` | `ekf_filter_node` | 1, Reliable |
| `/odom_rf2o` | `nav_msgs/Odometry` | `rf2o_laser_odometry` | `ekf_filter_node` | 2, Reliable |
| `/imu` | `sensor_msgs/Imu` | `imu_filter` | `ekf_filter_node`、`tf_broadcaster_imu` | 4, Reliable |
| `/ros_robot_controller/set_motor` | `MotorsState` | `odom_publisher`、`hand_gesture`、`body_control` ×2 | `ros_robot_controller` | 1, Reliable |
| `/ros_robot_controller/pwm_servo/set_state` | `SetPWMServoState` | 12 个节点 | `ros_robot_controller` | 1, Reliable |
| `/ros_robot_controller/bus_servo/set_position` | `ServosPosition` | 无（发布者写 `/servo_controller`） | `ros_robot_controller` | 1 |
| `/set_pose` | `PoseWithCovarianceStamped` | `odom_publisher` | 无 | 1 |
| `/app/cmd_vel`、`/cmd_vel` | `Twist` | 无 | `odom_publisher` | 1 |

EKF 的输入在 [ekf.yaml](src/driver/controller/config/ekf.yaml)：`odom0: odom_raw`、`odom1: odom_rf2o`、`imu0: imu`，`world_frame: odom`，`publish_tf: true`。`odom_publisher` 自己**不发布 TF**，只发 `odom_raw`；`rf2o` 显式 `publish_tf: false`。所以 `odom → base_footprint` 只有 EKF 一个来源。

### 3.2 传感器接入

| 话题 | 类型 | 发布者 | 订阅者 | QoS |
|---|---|---|---|---|
| `/scan_raw` | `sensor_msgs/LaserScan` | 外部雷达驱动（ldlidar / sllidar / ydlidar / MS200） | `lidar_app`、`line_following`、`slam_toolbox`、nav2 costmap | 驱动侧决定；两个 app 节点用 **BestEffort, depth 1** |
| `/ascamera/camera_publisher/rgb0/image` | `sensor_msgs/Image` | 外部 `ascamera`，或 `usb_cam` remap 而来 | 9 个节点 | 1 或 10, Reliable |
| `/joy` | `sensor_msgs/Joy` | 外部 `joy` | `joystick_control` | 默认 |
| `/ros_robot_controller/imu_raw` | `Imu` | `ros_robot_controller` | 外部 `imu_calib`（remap `raw`） | 1 |
| `/ros_robot_controller/{battery,button,sbus,joy}` | 各自类型 | `ros_robot_controller` | 无 | 1 |

`laser_filters` 节点在 [lidar.launch.py](src/peripherals/launch/lidar.launch.py) 里被注释掉了，`scan_topic` 参数实际不生效。雷达原始数据直接以 `scan_raw` 进入下游。

### 3.3 视觉与应用

| 话题 | 类型 | 发布者 | 订阅者 |
|---|---|---|---|
| `/color_detect/color_info` | `interfaces/ColorsInfo` | `color_detect` | `color_sorting`、`color_track` |
| `/color_detect/image_result` | `Image` | `color_detect` | `color_sorting` |
| `/yolov5/object_detect`、`/yolov5/object_image` | `ObjectsInfo`、`Image` | `yolov5`（example） | `body_track` |
| `/yolov5_ros2/object_detect`、`/result_img` | `ObjectsInfo`、`Image` | `yolov5_ros2` | `self_driving`（仅 object_detect） |
| `/hand_trajectory/points` | `interfaces/Points` | `hand_trajectory`（app 与 example 同名） | `hand_gesture`、`hand_gesture_control` |
| `/hand_detect/center` | `interfaces/Point2D` | `hand_detect` | `hand_track` |
| `*/image_result` | `Image` | 各应用节点 | 仓库内无订阅者，由 rviz2 / web_video_server 消费 |

### 3.4 语音与大模型

| 话题 | 类型 | 发布者 | 订阅者 |
|---|---|---|---|
| `/vocal_detect/asr_result` | `std_msgs/String` | `vocal_detect` | `agent_process` |
| `/vocal_detect/wakeup` | `std_msgs/Bool` | `vocal_detect` | `line_following`、`object_tracking`、`function_call`、`llm_*`、`vllm_*` |
| `/vocal_detect/angle` | `std_msgs/Int32` | `vocal_detect` | 无 |
| `/agent_process/result` | `std_msgs/String` | `agent_process` | `function_call`、`llm_*`、`vllm_*` |
| `/tts_node/tts_text` | `std_msgs/String` | 7 个决策节点 | `tts_node` |
| `/tts_node/play_finish` | `std_msgs/Bool` | `tts_node` | 7 个决策节点 |
| `/navigation_controller/reach_goal` | `std_msgs/Bool` | `navigation_controller` | `vllm_navigation` |
| `/goal_pose` | `geometry_msgs/PoseStamped` | `navigation_controller` | nav2 不直接订阅（走 action） |

### 3.5 服务

服务名遵循两组约定：节点内部用私有名 `~/xxx`，跨节点协作用绝对名或共享命名空间。

| 服务 | 类型 | 服务端 | 客户端 |
|---|---|---|---|
| `/vocal_detect/enable_wakeup` | `SetBool` | `vocal_detect` | 7 个决策节点 |
| `/vocal_detect/set_mode` | `SetInt32` | `vocal_detect` | `llm_control_move`、`vllm_navigation` |
| `/agent_process/set_model` | `SetModel` | `agent_process` | 7 个决策节点 |
| `/agent_process/set_prompt` | `SetString` | `agent_process` | 6 个决策节点 |
| `/agent_process/set_vllm_content` | `SetContent` | `agent_process` | `vllm_navigation` |
| `/object_tracking/{enter,set_running,set_large_model_target_color}` | `Trigger` / `SetBool` / `SetString` | `object_tracking` | `function_call`、`llm_color_track` |
| `/line_following/{enter,set_running,set_large_model_target_color}` | 同上 | `line_following` | `function_call`、`llm_visual_patrol` |
| `/color_detect/set_param` | `SetColorDetectParam` | `color_detect` | `color_sorting`、`color_track` |
| `/color_detect/set_circle_roi` | `SetCircleROI` | `color_detect` | `color_sorting` |
| `/navigation_controller/set_pose` | `SetPose2D` | `navigation_controller` | `vllm_navigation` |
| `/slam_toolbox/save_map` | `slam_toolbox/srv/SaveMap` | 外部 `slam_toolbox` | `map_save_node` |
| `/controller_manager/init_finish` | `Trigger` | **无** | `init_pose`、`body_control` ×3、`color_sorting`、`hand_gesture_control` |
| `/kinematics/{init_finish,set_pose_target}` | `Trigger` / `SetRobotPose` | **无** | `finger_control` |

每个可交互节点还提供一个 `~/init_finish` 健康检查服务，上层脚本或上位机用它判断节点是否就绪。

### 3.6 动作

全仓只有一个真实 Action 客户端，没有自定义 Action：

`large_models/navigation_controller.py` 使用 `nav2_simple_commander.BasicNavigator`，`goToPose()` 走 nav2 的 `/navigate_to_pose`（`nav2_msgs/action/NavigateToPose`），`cancelTask()` 走取消接口。goal、feedback、result 全部由 nav2 的 `bt_navigator` 承接。

### 3.7 核心数据流：从传感器到执行器

分层示意见 [拓扑示意图](diagrams/gpt-image-2.6-20261203-103512-01-01.png)。该图由生图模型产出，只表达分层与主链路，具体连边以本节表格为准。

```mermaid
flowchart TD
    LIDAR[雷达驱动] -->|/scan_raw<br/>LaserScan| APP[app 应用节点]
    LIDAR --> RF2O[rf2o]
    LIDAR --> SLAM[slam_toolbox / nav2]
    CAM[相机驱动] -->|/ascamera/.../image<br/>Image| APP
    CAM --> VIS[color_detect / yolov5]
    MCU[MCU] -->|/ros_robot_controller/imu_raw| IC[imu_calib]
    IC --> IF[imu_filter]
    IF -->|/imu| EKF[ekf_node]
    RF2O -->|/odom_rf2o| EKF
    ODOM[odom_publisher] -->|/odom_raw| EKF
    EKF -->|TF odom→base_footprint| SLAM
    EKF -->|TF odom→base_footprint| NAV[nav2]
    SLAM -->|/map, TF map→odom| NAV
    APP -->|/controller/cmd_vel<br/>Twist| ODOM
    NAV -->|cmd_vel| ODOM
    ODOM -->|/ros_robot_controller/set_motor<br/>MotorsState| MCU
    APP -->|/ros_robot_controller/pwm_servo/set_state| MCU
    VIS -->|/color_detect/color_info| APP
```

![](diagrams/gpt-image-2.6-20261203-104307-01-01.png)

图 3-1 本地化与控制两条主干示意图。生图只表达主干，箭头方向不代表精确连边，精确链路见下面的文字链。

用文字写同一条链：

```
雷达 + 轮式里程计 + IMU
  → /scan_raw + /odom_raw + /imu
  → ekf_node
  → TF odom→base_footprint
  → slam_toolbox（建图）或 nav2（定位导航）
  → cmd_vel_nav → velocity_smoother → /controller/cmd_vel
  → odom_publisher
  → /ros_robot_controller/set_motor
  → MCU 串口
```

应用层旁路：`app`、`large_models` 直接向 `/controller/cmd_vel` 写速度，与 nav2 共用同一条下行链路，没有仲裁。

---

## 4. Launch 启动体系

全仓 80 个 launch 文件。按职责分四层。

### 4.1 分层与用途

| 层 | 入口 | 作用 |
|---|---|---|
| 整机 | `bringup/launch/bringup.launch.py` | 自检、底盘、深度相机、雷达、rosbridge、web_video_server、app、手柄、初始位姿 |
| 底盘 | `driver/controller/launch/controller.launch.py` | 机器人模型、MCU 节点、IMU 滤波、EKF、里程计；`odom_publisher.launch.py` 是它的一部分 |
| 外设 | `peripherals/launch/{lidar,depth_camera,usb_cam,imu_filter,joystick_control,teleop_key_control}.launch.py` | 传感器与控制输入接入 |
| 应用 | `app/launch/*.launch.py`、`large_models/launch/*.launch.py`、`example/**/*.launch.py` | 单个功能的启动 |
| 建图 | `slam/launch/slam.launch.py`、`rtabmap_slam.launch.py` | `include/robot.launch.py`（底盘+外设）→ 延时 10 s → `include/slam_base.launch.py`（slam_toolbox） |
| 导航 | `navigation/launch/navigation.launch.py` | `include/robot.launch.py` → 延时 10 s → `include/bringup.launch.py`（Nav2 容器） |
| 多机 | `multi/launch/multi_controller.launch.py`、`joy_control.launch.py` | 编队 TF、命名空间、多机手柄 |

### 4.2 启动顺序

`bringup` 的实际顺序：`startup_check` → `controller.launch.py`（内部依次 `robot_description.launch.py` → `ros_robot_controller.launch.py` → `imu_filter.launch.py` → `odom_publisher` → `ekf_node`）→ 深度相机 → 雷达 → rosbridge → web_video_server → `app/start_app.launch.py` → 手柄 → `init_pose`。

`start_app.launch.py` 默认同时拉起 `lidar_app`、`line_following`、`object_tracking`、`hand_gesture`，`ar_app` 被注释掉。

`slam` 与 `navigation` 都通过 `slam/launch/include/robot.launch.py` 再拉一次底盘和外设。如果先跑 `bringup` 再跑 `navigation`，`controller` 和 `peripherals` 会被启动两次，`/dev/ttyACM0` 被两个 `ros_robot_controller` 实例抢占。设计上应当二选一。

### 4.3 关键启动参数

| 参数 | 默认 | 作用 | 出现位置 |
|---|---|---|---|
| `need_compile` | 环境变量，必填 | `True` 用 `get_package_share_directory`，否则落到 `/home/ubuntu/ros2_ws/src/...` 源码路径 | 几乎所有 launch |
| `MACHINE_TYPE` | 环境变量 | 选择 `MentorPi_Tank` 等底盘模型 | `mentorpi.xacro`、`odom_publisher` |
| `DEPTH_CAMERA_TYPE` | 环境变量 | `ascamera` / `aurora` / `usb_cam` | `depth_camera.launch.py`、app 节点 |
| `LIDAR_TYPE` | 环境变量 | `MS200` / `LD19` / `A1` / `G4` / `LD14P` | `lidar.launch.py` |
| `debug` | `false` | app 节点是否顺带拉起雷达、底盘、相机 | `app/launch/*` |
| `sim` | `false` | 是否用仿真时间 | `slam`、`navigation` |
| `map` | `map_01` | 地图文件名（不含 `.yaml`） | `navigation.launch.py` |
| `use_teb` | `true` | TEB 控制器，`false` 切 DWB | `navigation.launch.py` |
| `robot_name` / `master_name` | 环境变量 `HOST` / `MASTER` | 多机命名空间与前缀 | `slam`、`navigation` |
| `namespace` / `use_namespace` | `''` / `false` | 节点命名空间 | `controller`、`odom_publisher` |
| `enable_save` | `true` | 建图时是否暴露 `save_map` | `slam.launch.py` |
| `enable_odom` | `true` | 是否启用 EKF | `controller.launch.py` |
| `frame_prefix` | `''` | 多机 TF 前缀 | `robot_description`、`odom_publisher` |
| `camera_topic` | `ascamera/.../image` | `agent_process` 的输入图像 | `agent_process.launch.py` |
| `model` | `yolov5s` | YOLO 权重名 | `yolov5_ros2.launch.py` |

### 4.4 Launch 编写惯例

所有入口都用 `OpaqueFunction` 包住 `launch_setup`，因为要读取环境变量。组合用 `IncludeLaunchDescription`，需要命名空间时用 `GroupAction` + `PushRosNamespace`，需要等待上游节点时用 `TimerAction(period=10.0)`。这与 Nav2 官方示例的结构一致，新增 launch 时应沿用。

---

## 5. 关键机制

### 5.1 TF 树

活跃 URDF 由 [mentorpi.xacro](src/simulations/mentorpi_description/urdf/mentorpi.xacro) 按环境变量条件包含。展开后：

```
base_footprint
└── base_link                       [base_footprint_to_base_link, fixed]
    ├── base_chaais                 [base_chaais_to_base_link]
    ├── body_board_link             [body_board_link_to_base_link_joint]
    ├── imu_link                    [imu_joint]
    ├── lidar_frame                 [lidar_Joint]
    ├── depth_cam                   [cam_Joint]          # ascamera/aurora 时
    │   ├── ascamera_camera_link_0  [static_transform_publisher]
    │   └── ascamera_color_0        [static_transform_publisher]
    └── servo1_link                 [base_linkservo1_joint]
        └── bracker_1_link          [servo1_bracker_1_joint]
            └── servo_2_link        [brack_1_servo_2_joint]
                └── usb_cam_link    [usb_cam_joint]
```

运行时补三段：

`map → odom`：`slam_toolbox`（建图）或 nav2 `amcl`（导航）发布。两者互斥，同时开会互相覆盖。

`odom → base_footprint`：`ekf_filter_node` 发布，`world_frame: odom`，`publish_tf: true`。

`base_footprint → base_link` 及其以下：`robot_state_publisher` 从 xacro 发布。

三个已知问题：

`tf_broadcaster_imu` 广播 `imu_link → imu_frame`，父是 `imu_link`、子是 `imu_frame`。`imu_frame` 不在 URDF 中，这条边是悬挂的，只在 `imu_view.launch.py` 调试时启动。

`depth_camera.launch.py` 的 usb_cam 分支建立 `ascamera_camera_link_0 → depth_cam_color_frame`，但该分支下 `ascamera_camera_link_0` 不存在，TF 会被丢弃。

`urdf/imu.urdf.xacro` 和 `urdf/lidar.urdf.xacro` 与 `tank.xacro` 重复定义 `imu_link`、`lidar_frame`，父节点不同。当前未被 include，一旦加入就会产生双父节点，TF 树非法。

### 5.2 Nav2

Nav2 只在 `navigation` 包中配置，没有 `ros2_control`，也没有 MoveIt。

规划器固定为 `nav2_navfn_planner/NavfnPlanner`。控制器二选一：`use_teb:=true` 用 `teb_local_planner::TebLocalPlannerROS`，`false` 用 `dwb_core::DWBLocalPlanner`。代价地图三层：`StaticLayer` + `ObstacleLayer`/`VoxelLayer` + `InflationLayer`。辅助节点包括 `SimpleSmoother`、五种 `nav2_behaviors`（Spin、BackUp、DriveOnHeading、Wait、AssistedTeleop）、`WaypointFollower`、`VelocitySmoother`、两个 `LifecycleManager`。

速度链路经过一次重映射，必须记住：`controller_server` 输出 `cmd_vel_nav`，`velocity_smoother` 把它平滑成 `cmd_vel`。直接给 `controller_server` 发 `cmd_vel` 不会生效。

`controller_frequency: 10.0`，`odom_topic: /odom`（来自 EKF），`scan_topic: scan_raw`，`robot_base_frame: base_footprint`。所有 `use_sim_time` 都是 `False`。

`controller_manager/init_finish` 是本项目沿用的旧服务名，与 `ros2_control` 的 `controller_manager` 无关，容易被误认为使用 ros2_control。

### 5.3 QoS 策略

全场只有 2 处显式 QoS，其余使用默认 `RELIABLE`。

| 数据类别 | 当前配置 | 评估 |
|---|---|---|
| 控制指令 `/controller/cmd_vel` | 发布/订阅均 depth 1, Reliable | 正确，指令不丢 |
| 里程计 `/odom_raw`、`/odom_rf2o` | depth 1/2, Reliable | 可用；EKF 队列小，高频时会丢帧 |
| 雷达 `/scan_raw` | `lidar_app`、`line_following` 显式 BestEffort depth 1；slam_toolbox/nav2 用内部 sensor QoS | 匹配 |
| 图像 `/ascamera/.../image` | 全部 depth 1 或 10, Reliable | **有风险**：驱动若按 `SensorDataQoS`（BestEffort）发布，9 个订阅者会静默收不到数据 |
| 服务 | 默认 | 正常 |

仓库内没有任何 `SensorDataQoS` 用法。图像链路是否真的通，需要在设备上执行 `ros2 topic info -v /ascamera/camera_publisher/rgb0/image` 看驱动侧实际 Reliability。

---

## 6. 开发约定与扩展点

### 6.1 新增节点放哪里

按层放置，不要按文件类型：

驱动或硬件适配放 `driver/`；产品功能放 `app/`；教学演示放 `example/`；语音与大模型放 `large_models/`；纯启动与参数放 `slam/`、`navigation/` 这类启动包，不要在启动包里写节点。

跨包共享的算法、PID、图像工具放 `sdk`，不要复制到各包。当前 `example` 与 `app` 已经各自复制了一套巡线、颜色跟踪、手势逻辑，新代码不要继续复制。

### 6.2 命名与通信规范

可执行名用 snake_case，与节点名一致或可推导。节点名用功能名，避免 `controller`、`listener` 这类泛名。`app` 里 `lidar_controller` 的文件名与节点名 `lidar_app` 不一致，是反面例子。

流式数据走 topic，启停、参数、一次性查询走 service。现成模式是每个功能节点配一组 `~/enter`、`~/exit`、`~/set_running`、`~/init_finish`，新节点照此提供，上位机和决策层才能统一调用。

私有端点一律用 `~/`，跨节点端点用绝对名或同一命名空间下的相对名。当前大量使用 `'/controller/cmd_vel'` 这种绝对名，进入多机命名空间后会串台，新代码应改为相对名或参数化。

### 6.3 新增 launch 怎么组织

放在所属包的 `launch/` 下，文件名 `<功能>.launch.py`。公共子流程放 `launch/include/`。入口用 `OpaqueFunction`，路径通过 `need_compile` 分支解析。需要等待下游就绪时用 `TimerAction`，不要用 `sleep`。

如果新 launch 要拉起底盘，优先 include `controller.launch.py`，不要自己再拼 `ros_robot_controller` + `odom_publisher`。

### 6.4 改参数改哪个文件

| 要改的东西 | 文件 |
|---|---|
| 里程计线性/角速度修正 | [driver/controller/config/calibrate_params.yaml](src/driver/controller/config/calibrate_params.yaml) |
| EKF 输入、坐标系、频率 | [driver/controller/config/ekf.yaml](src/driver/controller/config/ekf.yaml) |
| 初始舵机脉宽 | [driver/controller/config/init_pose.yaml](src/driver/controller/config/init_pose.yaml) |
| IMU 标定矩阵与零偏 | [calibration/config/imu_calib.yaml](src/calibration/config/imu_calib.yaml) |
| SLAM 分辨率、回环、扫描话题 | [slam/config/slam.yaml](src/slam/config/slam.yaml) |
| Nav2 全局参数 | [navigation/config/nav2_params.yaml](src/navigation/config/nav2_params.yaml) |
| TEB / DWB 控制器 | [navigation/config/nav2_controller_teb.yaml](src/navigation/config/nav2_controller_teb.yaml)、`nav2_controller_dwb.yaml` |
| 颜色检测 ROI 与阈值 | [example/config/roi.yaml](src/example/config/roi.yaml) 及各功能 ROI YAML |
| 相机内参 | [peripherals/config/camera_info.yaml](src/peripherals/config/camera_info.yaml) |
| USB 相机曝光、分辨率 | [peripherals/config/usb_cam_param.yaml](src/peripherals/config/usb_cam_param.yaml) |
| 雷达过滤配置 | `peripherals/config/lidar_filters_config_*.yaml`（注意 `laser_filters` 当前未启动） |
| YOLO 权重与设备 | [yolov5_ros2/launch/yolov5_ros2.launch.py](src/yolov5_ros2/launch/yolov5_ros2.launch.py) 的 `parameters` |

`app` 的 6 个节点没有 YAML，行为由环境变量 `MACHINE_TYPE`、`DEPTH_CAMERA_TYPE`、`LIDAR_TYPE` 和代码内常量决定。要改这些节点，改代码。

### 6.5 新增接口

新增 msg/srv 时，视觉与通用接口放 `interfaces`，硬件接口放 `ros_robot_controller_msgs`，大模型交互放 `large_models_msgs`。三个包的 CMakeLists 都用 `rosidl_generate_interfaces` 显式列文件，加文件后必须同步修改列表，否则不会生成。

`interfaces` 已经和 `large_models_msgs` 重复定义了 `SetString.srv`。新增通用 setter 时不要再复制第三份。

---

## 7. 风险与待确认项

按影响排序。前五项建议在功能开发前处理。

| 级别 | 问题 | 证据 | 建议 |
|---|---|---|---|
| 高 | 6 个节点调用不存在的 `/controller_manager/init_finish` | [init_pose.py:20](src/driver/controller/controller/init_pose.py#L20)、[body_track.py:65](src/example/example/body_control/include/body_track.py#L65)、[color_sorting_node.py:54](src/example/example/color_sorting/color_sorting_node.py#L54)、[hand_gesture_control_node.py:35](src/example/example/hand_gesture_control/hand_gesture_control_node.py#L35) | 指向 `odom_publisher/init_finish`，或补一个服务端 |
| 高 | `start_app.launch.py` 同时启动 4 个写 `/controller/cmd_vel` 的节点 | [start_app.launch.py:44-50](src/app/launch/start_app.launch.py#L44-L50) | 加互斥启动或速度仲裁 |
| 高 | 17 个声明入口无源码 | `setup.py` 与源码对比 | 删除入口或补文件；当前占声明的 27% |
| 高 | 图像订阅全为 Reliable，驱动若为 BestEffort 会静默失效 | 193 处通信声明中 0 处 `SensorDataQoS` | 统一改 `SensorDataQoS`，并在设备上核对 |
| 中 | `/yolov5/start`、`/yolov5/stop` 有两个服务端 | example `yolov5` 与 `yolov5_ros2` 均用绝对名 | 给 example 节点加命名空间 |
| 中 | `ar_app` 订阅 `/depth_cam/rgb/image_raw`，无发布者 | [ar_app.py:106](src/app/app/ar_app.py#L106) | 改为 `/ascamera/camera_publisher/rgb0/image` |
| 中 | `bringup` 与 `navigation` 重复拉起 `controller`、`peripherals` | 两者都 include `robot.launch.py` 或 `controller.launch.py` | 明确二选一，或在 `robot.launch.py` 增加"仅当未启动"的守卫 |
| 中 | `example` 依赖 4 个不存在的包 | [finger_control.py:15-23](src/example/example/hand_trajectory/finger_control.py#L15-L23) | 补依赖或删除相关入口 |
| 中 | `app` 与 `example` 的 `hand_trajectory` 节点同名，话题冲突 | `main()` 里都传 `'hand_trajectory'` | 改节点名或加命名空间 |
| 中 | `sdk` 未被任何 `package.xml` 声明 | 17 个 `package.xml` 均无 `sdk` | 补 `<exec_depend>sdk</exec_depend>` |
| 低 | `depth_camera` 的 usb_cam 分支产生无父坐标系的 TF | [depth_camera.launch.py:57-70](src/peripherals/launch/depth_camera.launch.py#L57-L70) | 删除该静态 TF 或补父坐标系 |
| 低 | `imu.urdf.xacro`、`lidar.urdf.xacro` 与 `tank.xacro` 重复定义 | 两个文件均定义 `imu_link`/`lidar_frame` | 删除未使用文件，避免后续 include |
| 低 | `laser_filters` 被注释，`scan_topic` 参数不生效 | [lidar.launch.py:58](src/peripherals/launch/lidar.launch.py#L58) | 删除失效参数或恢复节点 |
| 低 | `multi` 的 `set_odom`、`tf_follower` 未注册入口 | `setup.py` 无对应 `console_scripts` | 补入口或删除 |
| 低 | `manifest` 之外生成物入库：`msc/` 缓存、`speech.egg-info` | `bringup/launch/msc`、`slam/launch/msc`、`large_models/.../speech.egg-info` | 加入 `.gitignore` |

待确认项，需要上机验证：

`ROS_DISTRO` 实际取值，用于确认 Jazzy 推断。

相机驱动发布 `/ascamera/camera_publisher/rgb0/image` 时实际的 Reliability 和 depth。

`slam_toolbox` 与 `nav2` 同时运行时 `map → odom` 的实际发布者，确认没有双发。

`sdk` 在 `install/` 下的实际安装路径，确认 6 个消费包能 import。

`speech` 包（`large_models/speech_pkg`）是随 `large_models` 一起安装还是单独 `pip install`，决定 `rosdep` 能否装齐。
