# Color-LIO 激光雷达惯性里程计与点云赋色系统

本项目基于 FAST-LIO 实现了激光雷达惯性里程计（LiDAR-Inertial Odometry），并集成了相机-激光雷达融合的点云赋色功能。系统支持 Livox MID360 等多款激光雷达，能够实时生成彩色点云地图,主要为无人机、无人设备等不同装备开发。

## 作者信息

**作者**：TJLYY
**邮箱**：2690692822@qq.com

## 许可说明

本项目仅供学习和研究使用。如需用于商业或者其他用途，请先联系作者获得许可。

## 项目特性

- **高精度激光雷达惯性里程计**：基于 FAST-LIO2 算法，实现快速、鲁棒的实时定位与建图
- **点云赋色功能**：通过相机-激光雷达融合，为点云添加 RGB 颜色信息，生成彩色点云地图
- **时间同步机制**：智能的时间戳匹配算法，支持不同频率的传感器数据同步（雷达 10Hz，相机 20Hz）
- **支持 MID360 激光雷达**：针对 Livox MID360 进行了优化配置

## 系统要求

### 操作系统和 ROS
- **Ubuntu >= 18.04**
- **ROS >= Melodic**

### 依赖库
- **PCL >= 1.8**
- **Eigen >= 3.3.4**
- **OpenCV >= 3.0**
- **livox_ros_driver2**

## 编译安装

### 1. 安装依赖

```bash
# 安装 PCL
sudo apt-get install libpcl-dev

# 安装 Eigen
sudo apt-get install libeigen3-dev

# 安装 OpenCV
sudo apt-get install libopencv-dev

# 安装 ROS 相关依赖
sudo apt-get install ros-melodic-cv-bridge ros-melodic-image-transport
```

### 2. 安装 Livox ROS 驱动

按照 [livox_ros_driver 官方文档](https://github.com/Livox-SDK/livox_ros_driver) 安装并配置。

**重要**：必须将 livox_ros_driver 的 setup.bash 添加到 `~/.bashrc` 文件中：
```bash
echo "source $Livox_ros_driver_dir$/devel/setup.bash" >> ~/.bashrc
```

### 3. 编译项目

```bash
cd ~/Downloads/dronebag/Fast_LIO2_ws
catkin_make
source devel/setup.bash
```

## 图像基础知识

在配置相机参数之前，了解一些基础的图像和相机模型知识将有助于更好地理解和使用本系统。

### 1. 针孔相机模型（Pinhole Camera Model）

针孔相机模型是最常用的相机成像模型，它将三维空间中的点投影到二维图像平面上。

**成像原理**：
- 光线从三维空间中的点出发，经过相机光心（针孔），投影到图像平面上
- 图像平面位于光心前方距离为焦距 f 的位置

**坐标系定义**：
- **世界坐标系（World Frame）**：描述物体在真实世界中的位置
- **相机坐标系（Camera Frame）**：
  - X 轴：指向图像右侧
  - Y 轴：指向图像下方
  - Z 轴：指向图像前方（光轴方向）
  - 原点：相机光心
- **图像坐标系（Image Frame）**：
  - u 轴：指向图像右侧（像素列）
  - v 轴：指向图像下方（像素行）
  - 原点：图像左上角
- **归一化图像坐标系（Normalized Image Frame）**：
  - 位于 Z=1 的平面上
  - 用于简化投影计算

### 2. 坐标变换流程

从三维点到像素坐标的变换过程：

```
世界坐标系 → 相机坐标系 → 归一化图像坐标系 → 像素坐标系
```

**步骤说明**：

1. **世界坐标系 → 相机坐标系**（外参变换）：
   ```
   P_camera = R * P_world + T
   ```
   其中 R 是旋转矩阵，T 是平移向量

2. **相机坐标系 → 归一化图像坐标系**（投影）：
   ```
   x_norm = X_camera / Z_camera
   y_norm = Y_camera / Z_camera
   ```

3. **归一化图像坐标系 → 像素坐标系**（内参变换）：
   ```
   u = fx * x_norm + cx
   v = fy * y_norm + cy
   ```
   其中 fx, fy 是焦距，cx, cy 是主点坐标

### 3. 相机内参（Intrinsic Parameters）

相机内参描述了相机本身的几何特性，包括：

- **焦距（Focal Length）**：fx, fy
  - 物理意义：相机镜头中心到图像平面的距离
  - 单位：像素（pixel）
  - fx 和 fy 通常接近相等，如果不同则表示像素不是正方形

- **主点（Principal Point）**：cx, cy
  - 物理意义：光轴与图像平面的交点
  - 理想情况下位于图像中心
  - 单位：像素（pixel）

**内参矩阵 K**：
```
K = [fx   0   cx]
    [0    fy  cy]
    [0    0   1 ]
```

### 4. 相机畸变（Camera Distortion）

由于实际镜头不是理想的针孔模型，会产生图像畸变，主要包括：

**径向畸变（Radial Distortion）**：
- 由镜头形状引起，表现为图像边缘的"桶形"或"枕形"畸变
- 系数：k1, k2, k3
- 影响：距离图像中心越远，畸变越明显

**切向畸变（Tangential Distortion）**：
- 由镜头与图像平面不平行引起
- 系数：p1, p2
- 影响：通常较小，但在高精度应用中需要考虑

**畸变校正公式**：
```
x_corrected = x * (1 + k1*r² + k2*r⁴ + k3*r⁶) + 2*p1*x*y + p2*(r²+2*x²)
y_corrected = y * (1 + k1*r² + k2*r⁴ + k3*r⁶) + p1*(r²+2*y²) + 2*p2*x*y
```
其中 r² = x² + y²

### 5. 外参（Extrinsic Parameters）

外参描述了相机坐标系相对于其他坐标系（如激光雷达坐标系）的位姿关系，包括：

- **旋转矩阵 R**：3×3 正交矩阵，描述方向关系
  - 性质：R^T * R = I（单位矩阵），det(R) = 1
  - 表示：从雷达坐标系到相机坐标系的旋转

- **平移向量 T**：3×1 向量，描述位置关系
  - 单位：米（m）
  - 表示：从雷达坐标系原点指向相机坐标系原点的向量（在相机坐标系中表示）

**外参变换公式**：
```
P_camera = R * P_lidar + T
```

### 6. 图像格式和编码

本系统使用的图像格式：

- **编码格式**：BGR8（Blue-Green-Red，8位每通道）
- **颜色空间**：BGR（OpenCV 默认格式，注意与 RGB 顺序相反）
- **像素值范围**：0-255（每个颜色通道）

**BGR vs RGB**：
- OpenCV 使用 BGR 格式存储图像
- 在赋色时需要注意颜色通道的顺序
- 点云中的 RGB 值需要从 BGR 转换：R = BGR[2], G = BGR[1], B = BGR[0]

### 7. 点云投影到图像

将激光雷达点云投影到相机图像的过程：

1. **坐标变换**：使用外参将点从雷达坐标系变换到相机坐标系
2. **投影**：使用内参将三维点投影到二维图像平面
3. **畸变校正**：应用畸变校正模型（本系统使用 OpenCV 的 `projectPoints` 函数自动处理）
4. **颜色提取**：根据投影后的像素坐标，从图像中提取对应的 RGB 值
5. **赋色**：将提取的颜色赋予对应的点云点

**注意事项**：
- 只有投影到图像范围内的点才能获得颜色
- 投影到图像外的点会被赋予默认颜色（灰色）
- 距离相机太近的点（盲区）会被过滤

## 相机内外参配置

### 配置文件位置

相机参数配置文件位于：`config/camera.yaml`

### 参数说明

#### 1. 相机内参（Camera Intrinsics）

相机内参矩阵 K 采用针孔相机模型（Pinhole Camera Model），格式为 3×3 矩阵：

```yaml
Camera.K: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ fx,  0.0, cx, 
           0.0, fy,  cy, 
           0.0, 0.0, 1.0 ]
```

**参数含义**：
- `fx`, `fy`：相机焦距（像素单位）
- `cx`, `cy`：主点坐标（图像中心点，像素单位）

**如何获取**：
- 使用 OpenCV 的相机标定工具（`calibrateCamera` 函数）
- 使用 ROS 的 `camera_calibration` 包进行标定
- 从相机厂商提供的技术文档中获取

**示例**：
假设标定得到的焦距为 `fx=605.12`, `fy=604.9`，图像分辨率为 640×480，则主点坐标为 `cx=320.0`, `cy=240.0`。

#### 2. 相机畸变系数（Distortion Coefficients）

畸变系数用于校正镜头畸变，采用 OpenCV 的畸变模型：

```yaml
Camera.D: !!opencv-matrix
   rows: 1
   cols: 5
   dt: d
   data: [ k1, k2, p1, p2, k3 ]
```

**参数含义**：
- `k1`, `k2`, `k3`：径向畸变系数
- `p1`, `p2`：切向畸变系数

**如何获取**：
- 与相机内参一起通过相机标定获得
- 通常广角镜头畸变较大，需要准确标定

**示例**：
```yaml
data: [ -0.1, 0.01, 0.0, 0.0, 0.0 ]  # 轻微畸变
```

#### 3. 雷达到相机外参（LiDAR-Camera Extrinsic）

外参描述了激光雷达坐标系到相机坐标系的变换关系。

##### 旋转矩阵 R（Rotation Matrix）

```yaml
Camera.Extrinsic.R: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ r11, r12, r13,
           r21, r22, r23,
           r31, r32, r33 ]
```

**参数含义**：
- 3×3 旋转矩阵，表示从激光雷达坐标系到相机坐标系的旋转变换
- 必须是正交矩阵（行列式为 1）

**如何获取**：
1. **手动测量**：根据雷达和相机的安装位置，计算旋转角度
2. **标定工具**：
   - 使用 `lidar_camera_calibration` 等 ROS 标定包
   - 使用 `calib_cam_lidar` 等开源工具
   - 使用棋盘格等标定板进行联合标定

**坐标系约定**：
- 通常相机坐标系：X 向右，Y 向下，Z 向前
- 雷达坐标系：根据具体雷达型号确定（MID360 通常为 X 向前，Y 向左，Z 向上）

**示例**：
如果雷达坐标系需要绕 Z 轴旋转 90 度才能对齐相机坐标系：
```yaml
data: [ 0.0, -1.0, 0.0,    # 绕 Z 轴旋转 90 度
        0.0,  0.0, -1.0,   # 绕 X 轴旋转 90 度
        1.0,  0.0,  0.0 ]
```

##### 平移向量 T（Translation Vector）

```yaml
Camera.Extrinsic.T: !!opencv-matrix
   rows: 3
   cols: 1
   dt: d
   data: [ tx, ty, tz ]  # 单位：米
```

**参数含义**：
- 3×1 平移向量，表示从激光雷达坐标系原点指向相机坐标系原点的向量（在相机坐标系中表示）
- 单位：米（m）

**如何获取**：
1. **直接测量**：使用卷尺等工具测量雷达和相机之间的物理距离
2. **标定工具**：与旋转矩阵一起通过标定工具获得

**测量方法**：
- 确定雷达坐标系原点位置（通常在雷达中心）
- 确定相机坐标系原点位置（通常在相机光心）
- 测量两者之间的相对位置（x, y, z）

**示例**：
如果相机位于雷达右侧 5cm，上方 10cm：
```yaml
data: [ 0.05, 0.0, -0.1 ]  # x=0.05m (右), y=0.0m, z=-0.1m (上)
```

### 完整配置示例

```yaml
%YAML:1.0
---
# 相机内参 (Pinhole Camera Model)
Camera.K: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ 605.12, 0.0, 320.5, 
           0.0, 604.9, 240.5, 
           0.0, 0.0, 1.0 ]

# 相机畸变系数
Camera.D: !!opencv-matrix
   rows: 1
   cols: 5
   dt: d
   data: [ -0.1, 0.01, 0.0, 0.0, 0.0 ]

# 激光雷达到相机的外参
Camera.Extrinsic.R: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ 0.0, -1.0, 0.0,
           0.0, 0.0, -1.0,
           1.0, 0.0, 0.0 ]

Camera.Extrinsic.T: !!opencv-matrix
   rows: 3
   cols: 1
   dt: d
   data: [ 0.05, 0.0, -0.1 ]
```

### 标定建议

1. **相机内参标定**：
   - 使用棋盘格进行多次拍摄（建议 20-30 张不同角度）
   - 确保棋盘格覆盖整个图像区域
   - 使用 `rosrun camera_calibration cameracalibrator.py` 进行标定

2. **外参标定**：
   - 确保雷达和相机时间同步
   - 使用标定板（如棋盘格）同时出现在雷达和相机视野中
   - 推荐使用专业的标定工具包，如 `lidar_camera_calibration`

3. **验证标定结果**：
   - 运行系统后，检查点云赋色是否准确
   - 观察彩色点云中物体的颜色是否与真实场景一致
   - 如果颜色错位，需要重新标定外参

## 运行使用

### 1. 配置 MID360 激光雷达参数

编辑 `config/mid360.yaml`，确保以下参数正确：

```yaml
common:
    lid_topic: "/livox/lidar"      # 激光雷达话题
    imu_topic: "/livox/imu"        # IMU 话题

publish:
    scan_bodyframe_pub_en: true    # 必须为 true，才能发布机体坐标系点云
```

### 2. 启动系统

```bash
cd ~/Downloads/dronebag/Fast_LIO2_ws
source devel/setup.bash

# 启动 FAST-LIO 和点云赋色节点
roslaunch fast_lio mapping_mid360.launch
```

### 3. 测试数据（Rosbag）

为了方便测试本项目的建图与点云赋色功能，可以使用以下测试数据包（包含激光雷达与相机数据）：

- **下载链接**：`https://pan.baidu.com/s/1Da97YNQSVIq67MlCGKgfmQ?pwd=1234`  
- **提取码**：`1234`

下载完成后，可将 bag 文件放置到任意目录，例如 `~/bags/fast_lio_test.bag`，然后使用如下命令进行回放：

```bash
rosbag play ~/bags/fast_lio_test.bag
```

建议先启动本项目的 launch 文件，再播放 rosbag，以保证话题能够正确接收和处理。

### 4. 启动传感器驱动

在另一个终端启动 Livox 驱动：

```bash
roslaunch livox_ros_driver2 livox_lidar_msg.launch
```

启动相机驱动（根据你的相机类型选择）：

```bash
# USB 相机示例
roslaunch usb_cam usb_cam-test.launch
```

### 5. 查看结果

- **原始点云**：`/cloud_registered_body`（机体坐标系点云）
- **彩色点云**：`/cloud_colored`（赋色后的点云）
- **图像话题**：`/usb_cam/image_raw`（相机图像）

在 RViz 中可视化：

```bash
rviz
```

添加以下显示项：
- PointCloud2: `/cloud_colored`（选择 Color 模式查看颜色）
- Image: `/usb_cam/image_raw`

## 话题说明

### 订阅话题

- `/usb_cam/image_raw` (sensor_msgs/Image, 20Hz)：相机图像数据
- `/cloud_registered_body` (sensor_msgs/PointCloud2, 10Hz)：FAST-LIO 输出的机体坐标系点云

### 发布话题

- `/cloud_colored` (sensor_msgs/PointCloud2, 10Hz)：赋色后的点云数据

## 时间同步机制

系统采用基于时间戳的最近邻匹配算法进行时间同步：

- **雷达频率**：10Hz（每 100ms 一帧）
- **相机频率**：20Hz（每 50ms 一帧）
- **同步策略**：当收到雷达点云时，在图像缓存中查找时间戳最接近的图像帧
- **时间差阈值**：默认 0.5 秒（可在代码中调整）

### 调试信息

如果遇到同步问题，系统会输出调试信息：

```
Buffer Size: 20 | PCL Time: 1234.567 | Img Range: [1234.500 - 1234.600] | Diff: 0.033
```

- `Buffer Size`：图像缓存中的帧数
- `PCL Time`：当前点云的时间戳
- `Img Range`：图像缓存的时间范围
- `Diff`：点云时间与最新图像时间的差值（正数表示雷达比图像快）

## 故障排查

### 问题1：警告 "No synchronized image found"

**可能原因**：
1. 图像话题未发布或话题名称不匹配
2. 时间戳差异过大
3. 传感器启动时间不同步

**解决方法**：
1. 检查话题：`rostopic list | grep image`
2. 检查时间戳：查看调试信息中的 `Diff` 值
3. 调整时间差阈值：修改代码中的 `min_diff` 参数

### 问题2：点云颜色不准确或错位

**可能原因**：
1. 相机内外参标定不准确
2. 外参配置错误

**解决方法**：
1. 重新标定相机内参
2. 重新标定雷达-相机外参
3. 检查 `camera.yaml` 中的参数是否正确

### 问题3：编译错误

**可能原因**：
缺少依赖库

**解决方法**：
```bash
# 安装 OpenCV
sudo apt-get install libopencv-dev

# 安装 cv_bridge
sudo apt-get install ros-melodic-cv-bridge

# 重新编译
cd ~/Downloads/dronebag/Fast_LIO2_ws
catkin_make
```

## 项目结构

```
FAST_LIO/
├── config/
│   ├── camera.yaml          # 相机内外参配置文件
│   └── mid360.yaml          # MID360 雷达配置文件
├── launch/
│   └── mapping_mid360.launch # MID360 启动文件
├── src/
│   ├── color_fusion_node.cpp # 点云赋色节点
│   ├── laserMapping.cpp      # FAST-LIO 主程序
│   └── preprocess.cpp        # 点云预处理
└── README.md                 # 本文档
```

## 注意事项

1. **时间同步**：确保 IMU 和激光雷达时间同步，这对 FAST-LIO 的精度至关重要
2. **外参精度**：雷达-相机外参的精度直接影响点云赋色的准确性，建议使用专业标定工具
3. **坐标系约定**：注意雷达和相机的坐标系定义，确保外参矩阵的方向正确
4. **内存管理**：系统会自动管理图像缓存，防止内存溢出

## 更新日志

- **2025-11**: 集成点云赋色功能，支持 MID360 激光雷达
- **2025-12**: 添加时间同步调试功能，优化同步算法
