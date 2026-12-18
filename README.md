# 装甲板识别与位姿解算（ROS2）

RoboMaster 装甲板识别考核工程：YOLO 检测装甲板四角点 → PnP 解算三维位姿 → 重投影验证 → TF 坐标转换 → Foxglove 可视化 → EMA 滤波平滑，支持 ROS2 终端实时调参。

## 功能

- **YOLO 检测**：ONNX 模型推理，输出装甲板类别、置信度、四个角点；letterbox 缩放 + 坐标还原 + 非极大值去重。
- **PnP 解算**：用 2D 角点 + 装甲板真实尺寸 + 相机内参/畸变，通过 `SOLVEPNP_IPPE` 求相机系三维位姿。
- **重投影验证**：`projectPoints` 把 3D 点投回图像，画红圈与绿点对比，计算 RMS 重投影误差（<1px 为达标）。
- **TF 坐标转换**：静态三层坐标系 `base_link → camera_link → camera_optical_frame`，用 `lookupTransform` + `doTransform` 把目标点转到机器人坐标系，发布 `/armor/target`。
- **EMA 滤波**：对目标位置做指数移动平均，抑制逐帧抖动，图上对比 `RAW` 与 `EMA` 距离。
- **实时调参**：`conf_thres`、`filter.alpha` 等参数可通过 ROS2 终端运行时修改，无需重启节点。

## 环境依赖

- ROS2（Lyrical / Humble 及以上）
- OpenCV 4、OpenCV DNN 模块
- C++17、ament_cmake
- Python 3（launch 启动文件）
- 依赖包：`rclcpp` `std_msgs` `sensor_msgs` `geometry_msgs` `tf2` `tf2_ros` `tf2_geometry_msgs`

## 目录结构

```
armor_ws/
├── src/armor_perception/
│   ├── CMakeLists.txt          # 编译配置
│   ├── package.xml             # ROS2 包依赖
│   ├── src/armor_node.cpp      # 核心节点（检测/PnP/重投影/TF/滤波）
│   ├── config/params.yaml      # 参数配置（内参/外参/阈值/滤波系数）
│   └── launch/armor.launch.py  # 一键启动文件
├── 0526.onnx                   # YOLO 装甲板检测模型（已包含）
└── original_video.mp4          # 测试视频（已包含）
```

## 快速开始

### 1. 放到工作区并编译

把本仓库内容放到 `~/armor_ws` 下，然后编译：

```bash
cd ~/armor_ws
colcon build --packages-select armor_perception
source install/setup.bash
```

### 2. 启动节点（launch 一键启动）

```bash
ros2 launch armor_perception armor.launch.py
```

也可以手动启动并指定参数文件：

```bash
ros2 run armor_perception armor_node --ros-args --params-file src/armor_perception/config/params.yaml
```

### 3. 启动 Foxglove bridge（另一个终端）

```bash
source /opt/ros/lyrical/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

### 4. Foxglove 可视化

连接 `ws://localhost:8765`（WSL 环境若连不上，改用 WSL 的 IP 地址）：

- **Image 面板**：Topic 选 `/armor/image`，压缩格式选 `jpeg`。可见绿点（YOLO 检测角点）、红圈（PnP 重投影角点）、`RMS` 误差、`RAW/EMA` 距离对比。
- **3D 面板**：Fixed Frame 填 `base_link`，查看 `base_link → camera_link → camera_optical_frame` 三层坐标系及 `/armor/target` 目标点。

## 参数说明

参数集中在 `src/armor_perception/config/params.yaml`：

| 参数 | 含义 | 默认值 |
|---|---|---|
| `model_path` | ONNX 模型路径 | `/home/ct/armor_ws/0526.onnx` |
| `video_path` | 测试视频路径 | `/home/ct/armor_ws/original_video.mp4` |
| `conf_thres` | YOLO 置信度阈值 | 0.3 |
| `filter.alpha` | EMA 滤波系数（越小越平滑） | 0.3 |
| `camera.fx/fy/cx/cy` | 相机内参 | 见文件 |
| `camera.dist` | 相机畸变系数 | 见文件 |

运行时调参示例（无需重启节点）：

```bash
ros2 param set /armor_node conf_thres 0.5
ros2 param set /armor_node filter.alpha 0.1
```

## 话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/armor/image` | `sensor_msgs/CompressedImage` | 叠加了检测/重投影/滤波信息的图像 |
| `/armor/target` | `geometry_msgs/PointStamped` | 滤波后目标在 `base_link` 下的三维位置 |
| `/tf_static` | `tf2_msgs/TFMessage` | 静态三层坐标系变换 |
