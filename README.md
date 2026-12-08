# bag_reader

仿照 `rosbag play` / `rosbag subscribe` 模型拆分的 **ROS1 bag 文件播放器**:

- **bag_reader(发布端)**: 解析 `.bag` 文件(文件头 / chunk / 连接索引 / 消息索引),通过 TCP 将消息流式发布给订阅端。
- **bag_subscriber(订阅端)**: 通过 TCP 订阅发布端数据,自动反序列化;图像消息用 OpenCV 窗口显示,点云消息(PointCloud2)转为 PCL 点云后用 `PCLVisualizer` 实时渲染。
- **rviz(可视化窗口,可选)**: 基于 Qt Widgets 的 rviz 风格可视化窗口。左侧为仿 Display 的可折叠订阅列表,右侧为 3D 点云视图(`QVTKOpenGLNativeWidget` 内嵌 VTK,与 rviz 同技术栈);`sensor_msgs/Image` 图像以可浮动/可停靠的面板呈现。需要 Qt6 时才会构建。

核心功能以 `player.hpp`(header-only) + 底层 `bag_rdr`(静态库)的形式对外暴露,
支持安装到本地后由其他 CMake 工程通过 `find_package(bag_reader)` 导入复用。

## 目录结构

```
.
├── CMakeLists.txt                  # 构建 + 安装 + CMake 包导出
├── cmake/
│   └── bag_readerConfig.cmake.in   # find_package 入口模板(转发 OpenCV/lz4 依赖)
├── include/
│   ├── player.hpp                  # 公共 API:Publisher / Subscriber / to_cv_mat / to_pcl_cloud
│   └── visualize.h                 # rviz 可视化窗口类的接口声明(Qt)
├── src/
│   ├── publish.cpp                 # 可执行程序 bag_reader(发布端)
│   ├── subscribe.cpp               # 可执行程序 bag_subscriber(订阅端)
│   └── visualize.cpp               # 可执行程序 rviz(仿 rviz 可视化窗口,需 Qt6)
├── third_party/
│   └── bag_rdr/                    # ROS1 bag 解析核心(静态库 bag_rdr)
└── tools/
    ├── gen_test_bag.py             # 生成含 /imu0 /cam0 /cam1 /leica 话题的 bag
    ├── gen_img_bag.py              # 生成含图像的 bag
    └── gen_cloud_bag.py            # 生成含 sensor_msgs/PointCloud2 的点云 bag
```

## 依赖

构建需要 **CMake ≥ 3.12**（`BZip2::BZip2` 目标需要 3.12+；Ubuntu 18.04+ / Homebrew cmake 均满足）。

| 依赖 | 用途 | 安装(macOS) | 安装(Ubuntu) |
| --- | --- | --- | --- |
| OpenCV(core/imgproc,highgui) | `to_cv_mat` 解码、订阅端可视化 | `brew install opencv` | `sudo apt install libopencv-dev` |
| lz4 | bag 数据解压 | `brew install lz4` | `sudo apt install liblz4-dev` |
| bz2 | bag 数据解压 | 系统自带 | `sudo apt install libbz2-dev` |
| PCL(common,visualization,可选) | 点云转换 `to_pcl_cloud()` 与 PCL 查看器 | `brew install pcl` | `sudo apt install libpcl-dev` |
| Qt6(Widgets,OpenGLWidgets,可选) | rviz 可视化窗口的 GUI | `brew install qt` | `sudo apt install qt6-base-dev` |
| VTK(GUISupportQt,可选) | rviz 右半 3D 视图(内嵌 VTK 渲染器) | `brew install vtk` | `sudo apt install libvtk9-dev` |

**平台自动适配**：CMakeLists 会自动识别平台——macOS 下探测 Homebrew 前缀
（`/opt/homebrew` 为 Apple Silicon，`/usr/local` 为 Intel）并补进 `CMAKE_PREFIX_PATH`
与 `pkg-config` 搜索路径，无需手动传参即可找到 brew/apt 安装的依赖。

**依赖查找的容错**：lz4 优先走 pkg-config，找不到 `.pc` 文件时自动回退 `find_library`
合成同款目标；bz2 优先用 CMake 的 `BZip2::BZip2` 目标，找不到时回退到裸库名 `bz2`。

PCL 为**可选依赖**：CMake 会探测 `find_package(PCL)`。

- 找到 `PCL common` → 启用 `to_pcl_cloud()`（PointCloud2 → pcl::PointCloud）；
- 同时找到 `common + visualization` → 额外启用订阅端点云查看器（宏 `BAG_PLAYER_HAVE_PCL_VIZ`）；
- 找不到 PCL → 点云转换与查看器均禁用，不影响其余功能。

Qt6 为**可选依赖**：CMake 探测 `find_package(Qt6 COMPONENTS Widgets OpenGLWidgets)`。

- 找到 Qt6 → 额外生成 `rviz` 可视化程序（仿 rviz 布局）；
- 未找到 Qt6 → 跳过 `rviz` 目标，不影响 bag_reader / bag_subscriber。

VTK 为**可选依赖**（仅 rviz 使用）：需同时具备 Qt6，且安装 VTK 的 GUISupportQt 组件。

- 找到 VTK → 定义宏 `BAG_PLAYER_HAVE_VTK_VIZ`，rviz 右侧启用内嵌 VTK 的 3D 点云视图；
- 未找到 VTK → rviz 仍可构建，3D 区域退化为占位面板（界面框架与图像显示不受影响）。

## 编译与安装

```bash
cd bag_reader

# 1. 打开构建目录(不存在则先创建)
mkdir -p build && cd build

# 2. 配置(自动发现 OpenCV / lz4 / PCL;macOS 自动定位 Homebrew 前缀)
cmake ..

# 3. 编译(两种写法等价:cmake 的默认生成器就是 Makefile)
cmake --build . -j
#   或:make -j

# 4. 安装到本地
cmake --install .
#   或:make install
```

> 通用流程亦可写作 `cd build && cmake .. && make -j`——`cmake -S . -B build` 与
> `cd build && cmake ..` 指向同一构建目录、生成同一套 Makefile，二者可互换。

要求 CMake ≥ 3.12。macOS 使用 Homebrew 装依赖、Ubuntu 使用 apt 装依赖均无需
额外 `-DCMAKE_PREFIX_PATH`（见"依赖"的"平台自动适配"）。

默认安装到 `$HOME/.local`(无需 sudo),生成:

```
~/.local/
├── bin/
│   ├── bag_reader                  # 发布端可执行文件
│   ├── bag_subscriber              # 订阅端可执行文件
│   └── rviz                        # rviz 风格可视化窗口(找到 Qt6 时安装)
├── include/
│   ├── player.hpp
│   ├── bag_rdr.hpp
│   └── common/...                  # bag_rdr 依赖的头文件
├── lib/
│   ├── libbag_rdr.a                # 静态库
│   └── cmake/bag_reader/           # CMake 包(bag_readerConfig.cmake 等)
```

如需装到其他位置:

```bash
cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/your/prefix   # 重新配置,改变安装前缀
cmake --install .
```

## 播放 bag 包

先准备一个 bag。可以用仓库内脚本生成测试数据:

```bash
python3 tools/gen_test_bag.py            # 生成含 /imu0 /cam0 /cam1 /leica 话题的 bag
python3 tools/gen_img_bag.py             # 生成含图像话题的 bag
python3 tools/gen_cloud_bag.py           # 生成含点云话题的 bag(话题默认 /points_raw)
python3 tools/gen_cloud_bag.py --topic /velodyne_points /tmp/cloud.bag   # 指定话题(配内置订阅端)
python3 tools/gen_cloud_bag.py --nan --topic /velodyne_points /tmp/cloud_nan.bag  # 部分点为 NaN/Inf 无效点
```

启动发布端(解析并流式发布),使用子命令形式:

```bash
# 用 play 子命令播放 bag;默认不播放
bag_reader play /path/to/file.bag
# 带选项播放:2 倍速,跳过开头 5 秒
bag_reader play rate 2 start 5 /path/to/file.bag
# 只播放 /velodyne_points 一个话题(可多次指定 topic 过滤)
bag_reader play topic /velodyne_points /path/to/file.bag
# 或使用安装后的可执行文件
~/.local/bin/bag_reader play /path/to/file.bag
# 只输入 bag_reader(不带子命令)会打印帮助信息
bag_reader
```

子命令:

| 子命令 | 说明 |
| --- | --- |
| `play` | 播放 bag,将消息流式发布给订阅端(**必须显式指定**) |
| `info` | 仅打印 bag 元信息(所有 topic / connection)后退出 |
| `help` | 显示帮助信息并退出 |

播放选项(仅对 `play` 有效,均为无前缀单词):

| 选项 | 说明 |
| --- | --- |
| `rate <x>` | 播放倍速(默认 1.0,如 `2` 表示 2 倍速) |
| `start <sec>` | 跳过开头 N 秒再播放 |
| `no-wait` | 尽快迭代,不等待真实时间(倍速忽略) |
| `loop` | 播完后从头循环播放(Ctrl-C 结束;期间保持订阅端连接不断开) |
| `topic <name>` | 只发布指定话题(可重复出现;订阅端会协商匹配的话题) |

发布端启动后会监听一个自动分配的 TCP 端口(从 11411 起找空闲端口),并**阻塞等待**订阅端连接:

```
listening     : tcp://0.0.0.0:11411
waiting for a subscriber to connect...
```

### 双向等待

发布端与订阅端采用**双向握手等待**:任意一方先启动都会被阻塞,直到另一方出现才开始工作。

| 端 | 行为 |
| --- | --- |
| 发布端先启动 | `accept_clients()` 阻塞等待订阅端连入,再来一个订阅端接入一个 |
| 订阅端先启动 | 每 500ms 重扫端口范围,找不到发布端就一直等待(提示限频 2s) |

因此 `bag_reader` 与 `bag_subscriber` 谁先启动都可以,另一方随后启动即自动互相连接。

## 可视化窗口 rviz(需 Qt6 构建)

独立的 rviz 风格可视化窗口,需与发布端配合使用(同一台机器上的自动端口扫描),不需要提前指定话题类型 —— 消息类型在数据到达时自动识别。需先在发布端 `bag_reader play` 播放 bag,再启动本窗口（见上方"双向等待"）。

```bash
# 方式一:不带参数启动,启动后用界面上的 Add 按钮选择发布端当前的话题
rviz
# 方式二:命令行直接指定要订阅的话题(无前缀单词,类型运行时自动识别)
rviz /imu0 /cam1/image_raw /velodyne_points
```

界面布局(仿 ROS1 rviz):

| 区域 | 说明 |
| --- | --- |
| 左侧 Displays 面板 | 每条订阅为一个可折叠的 Display 行,含 **Name / datatype / Count / Info** 四列;Name 可双击重命名;展开后出现话题下拉栏,可切换到同类型的其他话题 |
| Add / Remove / Reset | Add 弹出当前发布端的全部话题(双击加入);Remove 移除选中订阅;Reset 一键清除所有订阅的统计信息与图像显示(变黑图),仅保留订阅配置 |
| 图像面板 | 订阅 `sensor_msgs/Image` 话题后,自动在左侧 Displays 面板下方(左下角)创建图像窗口;多个图像默认垂直分栏并列、可调整占比;每个窗口左上角"✕"关闭即移除对应订阅;标题栏可拖动到上/下/左/右嵌入或脱出为独立浮动窗口 |
| 右侧 3D 视图 | `QVTKOpenGLNativeWidget` 内嵌 VTK 渲染器,实时渲染 `sensor_msgs/PointCloud2` 点云(暖色调点 + 坐标轴);未启用 VTK 时该区域为占位面板 |

点云渲染行为:

- 按 PointField 布局逐点解析 x / y / z(**NaN / Inf 无效点自动过滤**),点大小 2px;
- 首帧有效点云到达后自动 `ResetCamera` 对准数据包围盒,并放宽近/远裁剪面;
- 与发布端配合工作时,窗口底部状态条会反馈连接 / 扫描 / 计数等信息。

> 依赖:Qt6(Widgets / OpenGLWidgets)。3D 点云视图需额外安装带 GUISupportQt 组件的 VTK;
> 未找到 VTK 时 rviz 仍可正常使用(仅 3D 区域为占位面板,信息列表与图像显示不受影响)。

## 订阅 topic

### 方式一:使用内置订阅端(零配置)

```bash
bag_subscriber
```

无需任何参数 —— 自动扫描本机发布端端口并连接。内置订阅端采用**显式静态订阅器写法**(与 `src/subscribe.cpp` 一一对应),固定订阅以下话题:

| 话题 | 消息类型 | 处理方式 |
| --- | --- | --- |
| `/imu/data` | sensor_msgs/Imu | 打印四元数 / 角速度 / 加速度 |
| `/zed2/camera/left/image_raw` | sensor_msgs/Image | OpenCV 窗口显示 |
| `/zed2/camera/right/image_raw` | sensor_msgs/Image | OpenCV 窗口显示 |
| `/leica/position` | geometry_msgs/PointStamped | 打印坐标 |
| `/velodyne_points` | sensor_msgs/PointCloud2 | PCL 查看器实时渲染(**需编译时启用 PCL + VTK**) |

点云渲染行为:
- 按 `PointField` 布局逐点解析 x / y / z(**NaN / Inf 无效点自动过滤**);
- 首帧有效点云到达后自动 `resetCamera()` 对准数据包围盒,并放宽近/远裁剪面,
  避免范围大的点云(如 Velodyne)落到视野外或显示为黑屏;
- 点大小 2px,深色背景;窗口标题为话题名;
- 关闭点云窗口或按 `ESC` 可结束订阅。

### 方式二:在自己的程序中订阅

参照 [src/subscribe.cpp](src/subscribe.cpp),使用 `bag_player::Subscriber`:

```cpp
#include "player.hpp"
#include <opencv2/opencv.hpp>

// 回调签名必须是:bool cb(const MSG&) —— 参数为 const 引用
// 回调参数类型决定该 topic 反序列化成的消息结构:
//   const Imu&           -> /imu/data          传感器 IMU
//   const Image&         -> 图像话题            可转 cv::Mat 显示
//   const PointStamped&  -> /leica/position    激光雷达坐标
//   const PointCloud2&   -> 点云话题            可转 PCL 点云渲染

static bool callback_imu0(const bag_player::Imu& msg)
{
    printf("imu: t=%.6f\n", (double)msg.sec + (double)msg.nsec * 1e-9);
    return true;                       // 返回 false 可中止接收
}

static bool callback_cam0(const bag_player::Image& msg)
{
    cv::Mat frame = bag_player::to_cv_mat(msg);   // 原始字节 -> cv::Mat
    if (!frame.empty()) {
        cv::imshow("cam0", frame);
        cv::waitKey(1);
    }
    return true;
}

static bool callback_cloud(const bag_player::PointCloud2& msg)
{
    pcl::PointCloud<pcl::PointXYZ> cloud;
    size_t pts = bag_player::to_pcl_cloud(msg, cloud);   // 按布局转 PCL;NaN/Inf 已过滤
    printf("cloud: %zu valid points\n", pts);
    return true;                       // 交给你自己的渲染/处理逻辑
}

int main()
{
    bag_player::Subscriber sub;
    sub.subscribe("/imu/data", callback_imu0);                     // 一步订阅
    sub.subscribe("/cam0/image_raw", callback_cam0);
    sub.subscribe("/velodyne_points", callback_cloud);             // 点云(需启用 PCL)

    sub.wait();                          // 阻塞等待订阅结束(或 is_active() 轮询)
    return 0;
}
```

> 注:`to_pcl_cloud` 只有编译时找到 PCL(`BAG_PLAYER_HAVE_PCL`)才存在;使用前用
> `#ifdef BAG_PLAYER_HAVE_PCL` 保护,或让工程依赖链接了 `bag_reader::bag_player`
> 且环境装有 PCL 即可。

常用接口:

| 接口 | 说明 |
| --- | --- |
| `subscribe(topic, cb)` | 一步订阅,回调参数类型决定解码目标(C++11 起可用 lambda) |
| `is_active()` | 后台接收/派发是否仍在运行 |
| `wait()` | 阻塞等待后台线程结束 |
| `disconnect()` | 主动断开并停止接收 |
| `bag_player::to_cv_mat(const Image&)` | 图像消息转 `cv::Mat`(编码不支持时返回空 Mat) |
| `bag_player::to_pcl_cloud(const PointCloud2&, pcl::PointCloud<pcl::PointXYZ>&)` | 点云按 PointField 布局转 PCL,过滤 NaN/Inf,返回有效点数 |

## 在 CMake 工程中导入

bag_reader 已导出为标准 CMake 包,其他工程通过 `find_package` 即可复用。

### 1. 告知查找路径(配置时指定)

```bash
cmake -B app-build -DCMAKE_PREFIX_PATH=$HOME/.local
```

> 若安装到自定义前缀,替换为对应路径;也可用 `export CMAKE_PREFIX_PATH=$HOME/.local` 使其全局生效。

### 2. 工程 CMakeLists.txt

```cmake
cmake_minimum_required(VERSION 3.12.0)   # bag_reader 导出的目标要求 3.12+(BZip2::BZip2)
project(my_app CXX)

find_package(bag_reader REQUIRED)     # 自动解析 OpenCV(core/imgproc)、lz4、BZip2 依赖

add_executable(my_app main.cpp)

# 方式 A:推荐,完整功能(发布/订阅 + 图像解码)
target_link_libraries(my_app PRIVATE bag_reader::bag_player)

# 方式 B:仅需 bag 解析(更轻量,不引入 OpenCV)
# target_link_libraries(my_app PRIVATE bag_reader::bag_rdr)
```

### 3. 完整示例

参见 A-LOAM 工程(`/Users/sunqiang/project/aloam`):`find_package(bag_reader)` +
`target_link_libraries(aloam PRIVATE bag_reader::bag_player opencv_highgui)`。

> 注意:若程序直接使用 OpenCV HighGUI(`imshow` / `waitKey`,如显示图像窗口),
> 需要额外 `find_package(OpenCV REQUIRED COMPONENTS highgui)` 并链接 `opencv_highgui`,
> 因为 `bag_reader::bag_player` 只传递 `core` / `imgproc`。

### 导出目标一览

| 目标 | 说明 |
| --- | --- |
| `bag_reader::bag_player` | 完整 player.hpp API,依赖 bag_rdr + OpenCV core/imgproc(找到 PCL 时追加 pcl_common) |
| `bag_reader::bag_rdr` | 仅 ROS1 bag 解析(lz4 + bz2),无网络 / 无可视化 |

## 常见问题

- **找不到 `bag_reader`**:`Could not find bag_reader` → 检查 `CMAKE_PREFIX_PATH` 是否指向安装目录。
- **版本更新**:在 bag_reader 工程目录 `cd build && cmake --install .` 即可覆盖旧文件。
- **链接 HighGUI 报错**:见上文"完整示例"的注意项,显式链接 `opencv_highgui`。
- **点云窗口黑屏 / 看不到点**:先看订阅端终端 `points=N` 打印——
  - `points=0`:解析失败,检查该点云是否有 x/y/z 字段;
  - `points>0` 但黑屏:确认是否首帧自动对准视角生效(重新订阅一次);
    若坐标范围异常巨大(如 `1e+06` 量级),说明数据本身带大气位偏移,需在渲染侧再处理。
- **消息数远少于 bag 总数**:发布端与订阅端采用 TCP 实时流式,订阅端需在播放期间保持连接;`no-wait` 模式会尽快播完,可先用 `rate 2` 之类倍速播放观察。