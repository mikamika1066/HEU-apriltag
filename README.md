# 视觉组校内赛 · ChArUco 板识别与位姿解算 项目报告

## 0. 基本信息

- 姓名：张一铭
- 学号：2026940210
- 完成日期：2026.12.7


## 1.项目概要

### 1.1 项目结构
```
board_recognizer
└── include
    ├── board_detector.hpp
    └── recognizer_node.hpp
└── src
    ├── board_detector.cpp
    ├── recognizer_node.cpp
    └── main.cpp
└── launch
    └── recognize.launch.py
└── CMakeLists.txt
└── package.xml
```

### 1.2 类设计

|   类名   |     职责     |  位置    |
| --- | --- | --- |
| DetectorNode | 负责处理所有需要通过ROS2节点publish或subscribe的内容 | recognizer_node.hpp|
| BoardDetector | 仅负责Charuco板子解算相关 | board_detector.hpp |

## 2.实现思路

### 2.1 订阅及各节点实现
1. 在DetectorNode构造了订阅图像和标定参数的`Image_sub_`及`INFO_sub_`节点,及姿态发布，识别状态发布，调试图发布节点
2. 在`recognizer_node.cpp`中初始化
3. 通过函数`INFOsubscribe`从订阅的`msg`消息中copy相机的内参和畸变系数
并记录图像的尺寸;并使用try-catch语句处理可能的报错，防止终止整个程序
4. 若收到的`msg`图片合法(尺寸与`INFOsnscribe`中记录的一致)，使用`cv_bridge::toCvShare()`函数将`msg`消息转换为`cv::Mat`矩阵.

#### 2.1.2 定时器的实现
1. 构造`rclcpp::TimerBase::SharedPtr`
2. 每`100ms`调用一次`stalemonitor()`,用来在超时时在函数内发送`stale=true`


### 2.2 解算
0. 使用`cv::aruco::DICT_4X4_50`字典以及板参数创建`Chauco`板子，使用默认`cv::aruco::DetectorParameters`参数
1. 使用`cv::aruco::detectMarkers()`函数解算每个ArUco码的ID及角点位置
2. 将`markerCorners`, `markerIDs`代入`cv::aruco::interpolateCornersCharuco()`插值角点，得到charuco的角点和ID
3. 将`charucoCorner`, `charucoID`代入`cv::aruco::estimatePoseCharucoBoard()`进行位姿估计，得到`tvec`和`rvec`(原点为板角)
4. 换系至板心
5. 返回`Result`类数据

### 2.3 位姿计算及发布

1. 根据传回的`valid`判断解算是否成功
2. 直接读取`msg`中的`header`.使用`tvec`导出位置，使用`rvec`转四元数后导出位姿四元数
3. 若解算成功，则通过`Pose_pub_`节点发布
4. 功能函数返回位姿并存入成员变量

### 2.4 状态发布

1. 创建发布类
2. `header`直接赋值，`tag_ids`,`pose_valid`从传入的`Result`中读取
3. 若已有成功帧，由`2.3 4.`中保存的位姿为位姿及时间戳赋值，计算`pose_age_sec`;
若无历史位姿`pose_age_sec`赋`-1`
4. `Status_pub_`节点publish状态
5. 返回`pose_age_sec`

### 2.5 标记

1. copy原图
2. 使用`cv::projectPoints`投影原点为二维像素点
3. 通过`ostringstream`将`tvec`中数据导出并创建原点坐标字符串和`STALE`
4. 判断`valid`,若解算成功画坐标轴，利用`cv::putText()`在左上角打印原点位置，利用二维像素点坐标在原点处画点
5. 若不成功则打印`STALE` + 2.4中返回的`pose_age_sec`
6. 随后判断`markerIDs`和`charucoCorner`是否有值，若有，则画`Aruco`和`Charuco`的边框和ID
7. 返回copy的Image

### 2.6 图像发布

1. 使用`cv_bridge::CvImage().toImageMsg()`将`cv::Mat`转为ROS2`msg`消息
2. `Image_pub_`节点publish


### 2.x 几个重要功能函数

| 函数名 | 功能 | 类 |
| --- | --- | --- |
| stalemonitor | 1. 在定时器节点实现时调用 <br> 2. 若当前时刻与`last_image_time_`之差大于阈值，调用`publishStutus()`,`STALE`为`true` | DetectorNode|
|toQuater | 1. 调用`cv::Rodrigues`将`rvec`转换成了旋转矩阵 `tf2::Matrix3x3`<br>2.再通过`QuaMat.getRotation()`转为`tf2::Quaternion`四元数 | DetectorNode |
| changeOrigin | 1. 使用`cv::Rodrigues()`将旋转向量`rvec`转换为旋转矩阵<br> 2. 公式$t_{new}=R_{old}*O_{new\_in\_old}+t_{old}$ |BoardDetector
​
## 3.坐标轴方向
| 坐标轴 | 方向(相对于摄像机) | 颜色 |
| --- | --- | --- |
| x轴 | 右 | 红 |
| y轴 | 上 | 绿 |
| z轴 | 垂直于板面向外 | 蓝 |

## 4.编译与启动方法

```bash
# 编译
cd ~/HEU-apriltag

source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

```bash
# 运行
source /opt/ros/humble/setup.bash && source install/setup.bash

ros2 launch board_recognizer recognize.launch.py source:=video \
  video_path:="$PWD/media/Video_20261122192405053.avi" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml" \
  loop:=true  # 让视频循环播放，便于测试时观察
```

```bash
cd ~/HEU-apriltag
source /opt/ros/humble/setup.bash && source install/setup.bash

ros2 run rqt_image_view rqt_image_view #打开调试图
```

## 5. 测试结果与存在问题

![测试图](image.png)
1. 边缘角点缺失
2. 角点仅在中部位置较贴合，在其余部分角点
有明显偏移
3. 调试视频有卡顿
