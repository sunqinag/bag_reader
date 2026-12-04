# bag_reader

仿照 `rosbag play` / `rosbag subscribe` 模型拆分的 **ROS1 bag 文件播放器**:

- **bag_reader(发布端)**: 解析 `.bag` 文件(文件头 / chunk / 连接索引 / 消息索引),通过 TCP 将消息流式发布给订阅端。
- **bag_subscriber(订阅端)**: 通过 TCP 订阅发布端数据,自动反序列化,图像用 OpenCV 可视化。

核心功能以 `player.hpp`(header-only) + 底层 `bag_rdr`(静态库)的形式对外暴露,
支持安装到本地后由其他 CMake 工程通过 `find_package(bag_reader)` 导入复用。

## 目录结构

```
.
├── CMakeLists.txt                  # 构建 + 安装 + CMake 包导出
├── cmake/
│   └── bag_readerConfig.cmake.in   # find_package 入口模板(转发 OpenCV/lz4 依赖)
├── include/
│   └── player.hpp                  # 公共 API:Publisher / Subscriber / to_cv_mat
├── src/
│   ├── publish.cpp                 # 可执行程序 bag_reader(发布端)
│   └── subscribe.cpp               # 可执行程序 bag_subscriber(订阅端)
├── third_party/
│   └── bag_rdr/                    # ROS1 bag 解析核心(静态库 bag_rdr)
└── tools/
    ├── gen_test_bag.py             # 生成测试用 bag
    └── gen_img_bag.py              # 生成含图像的 bag
```

## 依赖

| 依赖 | 用途 | 安装(macOS) |
| --- | --- | --- |
| OpenCV(core/imgproc,highgui) | `to_cv_mat` 解码、订阅端可视化 | `brew install opencv` |
| lz4 | bag 数据解压 | `brew install lz4` |
| bz2 | bag 数据解压 | 系统自带 |

## 编译与安装

```bash
cd bag_reader

# 1. 配置(自动发现 OpenCV / lz4)
cmake -S . -B build

# 2. 编译
cmake --build build -j

# 3. 安装到本地
cmake --install build
```

默认安装到 `$HOME/.local`(无需 sudo),生成:

```
~/.local/
├── bin/
│   ├── bag_reader                  # 发布端可执行文件
│   └── bag_subscriber              # 订阅端可执行文件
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
cmake -S . -B build -DCMAKE_INSTALL_PREFIX=/your/prefix
cmake --install build               # 等价于 cmake --install build --prefix /your/prefix
```

## 播放 bag 包

先准备一个 bag。可以用仓库内脚本生成测试数据:

```bash
python3 tools/gen_test_bag.py       # 生成含 /imu0 /cam0 /cam1 /leica 话题的 bag
python3 tools/gen_img_bag.py        # 生成含图像话题的 bag
```

启动发布端(解析并流式发布),使用子命令形式:

```bash
# 用 play 子命令播放 bag;默认不播放
bag_reader play /path/to/file.bag
# 带选项播放:2 倍速,跳过开头 5 秒
bag_reader play rate 2 start 5 /path/to/file.bag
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

发布端启动后会监听一个自动分配的 TCP 端口,并**阻塞等待**订阅端连接
(发布端与订阅端互相等待,任意一端先启动都可以):

```
listening     : tcp://0.0.0.0:16218
waiting for a subscriber to connect...
```

### 双向等待

发布端与订阅端采用**双向握手等待**:任意一方先启动都会被阻塞,直到另一方出现才开始工作。

| 端 | 行为 |
| --- | --- |
| 发布端先启动 | `accept_clients()` 阻塞等待订阅端连入,再来一个订阅端接入一个 |
| 订阅端先启动 | 每 500ms 重扫端口范围,找不到发布端就一直等待(提示限频 2s) |

因此 `bag_reader` 与 `bag_subscriber` 谁先启动都可以,另一方随后启动即自动互相连接。

## 订阅 topic

### 方式一:使用内置订阅端(零配置)

```bash
bag_subscriber
```

无需任何参数 —— 自动扫描本机发布端端口并连接,自动订阅发布端声明的全部话题,
图像话题用 OpenCV 窗口显示,其余话题打印消息字段。

### 方式二:在自己的程序中订阅

参照 [src/subscribe.cpp](src/subscribe.cpp),使用 `bag_player::Subscriber`:

```cpp
#include "player.hpp"
#include <opencv2/opencv.hpp>

// 回调签名必须是:bool cb(const MSG&) —— 参数为 const 引用
// 回调参数类型决定该 topic 反序列化成的消息结构:
//   const Imu&           -> /imu0            传感器 IMU
//   const Image&         -> 图像话题          可转 cv::Mat 显示
//   const PointStamped&  -> /leica/position  激光雷达坐标

static bool on_imu0(const bag_player::Imu& msg)
{
    printf("imu: t=%.6f\n", (double)msg.sec + (double)msg.nsec * 1e-9);
    return true;                       // 返回 false 可中止接收
}

static bool on_cam0(const bag_player::Image& msg)
{
    cv::Mat frame = bag_player::to_cv_mat(msg);   // 原始字节 -> cv::Mat
    if (!frame.empty()) {
        cv::imshow("cam0", frame);
        cv::waitKey(1);
    }
    return true;
}

int main()
{
    bag_player::Subscriber sub;
    sub.subscribe("/imu0", on_imu0);              // 订阅 topic,一个 Subscriber 可接多个话题
    sub.subscribe("/cam0/image_raw", on_cam0);

    sub.wait();                                  // 阻塞等待订阅结束(或 is_active() 轮询)
    return 0;
}
```

常用接口:

| 接口 | 说明 |
| --- | --- |
| `subscribe(topic, cb)` | 一步订阅,回调参数类型决定解码目标(C++11 起可用 lambda) |
| `is_active()` | 后台接收/派发是否仍在运行 |
| `wait()` | 阻塞等待后台线程结束 |
| `disconnect()` | 主动断开并停止接收 |
| `bag_player::to_cv_mat(const Image&)` | 图像消息转 `cv::Mat`(编码不支持时返回空 Mat) |

## 在 CMake 工程中导入

bag_reader 已导出为标准 CMake 包,其他工程通过 `find_package` 即可复用。

### 1. 告知查找路径(配置时指定)

```bash
cmake -B app-build -DCMAKE_PREFIX_PATH=$HOME/.local
```

> 若安装到自定义前缀,替换为对应路径;也可用 `export CMAKE_PREFIX_PATH=$HOME/.local` 使其全局生效。

### 2. 工程 CMakeLists.txt

```cmake
cmake_minimum_required(VERSION 3.10.0)
project(my_app CXX)

find_package(bag_reader REQUIRED)     # 自动解析 OpenCV(core/imgproc)、lz4 依赖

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
| `bag_reader::bag_player` | 推荐。完整 player.hpp API,依赖 bag_rdr + OpenCV core/imgproc |
| `bag_reader::bag_rdr` | 仅 ROS1 bag 解析(lz4 + bz2),无网络 / 无可视化 |

## 常见问题

- **找不到 `bag_reader`**:`Could not find bag_reader` → 检查 `CMAKE_PREFIX_PATH` 是否指向安装目录。
- **版本更新**:在 bag_reader 工程目录重新 `cmake --install build` 即可覆盖旧文件。
- **链接 HighGUI 报错**:见上文"完整示例"的注意项,显式链接 `opencv_highgui`。