// bag_subscriber (订阅端) - 通过 TCP 订阅发布端数据并输出/可视化。
//
// 职责：不接触任何 bag 文件，只通过 TCP 连接发布端（bag_reader）。
// 完全模仿 ROS1 的订阅写法：
//   Subscriber sub;                       // ① 先建订阅器
//   sub.subscribe(topic, callback_func);  // ② 一步完成订阅
// callback_func 为外部实现的回调函数（on_imu0 / on_cam1 / on_cam0 / on_leica）。
// subscribe 根据回调参数类型自动把原始 net_message 解码为对应的消息结构：
//   on_imu0(const Imu&)           -> /imu0           (sensor_msgs/Imu)
//   on_cam1(const Image&)         -> /cam1/image_raw (sensor_msgs/Image)
//   on_cam0(const Image&)         -> /cam0/image_raw (sensor_msgs/Image)
//   on_leica(const PointStamped&) -> /leica/position (geometry_msgs/PointStamped)
// subscribe 内部自动完成 TCP 握手 + 后台接收线程 + 消息缓存 + 解码 + 回调派发，
// 调用方无需创建/join 任何线程，等待须用 sub.wait()。
//
//   - 图像 topic 用 OpenCV 可视化
//   - 其余 topic 打印消息元信息 + 结构字段
//
// Usage:
//   bag_subscriber
//
// 无需任何参数：自动连接本机发布端（host 与端口均由 Subscriber 内部发现），
// 端口号从 11411 起逐端口探测握手定位，全程无需人为配置。
//
// 本文件是四个话题的显式 demo：不借助结构体/数组/循环/包装函数，直接在
// main 里逐个调用 sub.subscribe(topic, callback_func) 完成订阅。
// 由于回调是外部自由函数，订阅器、计数器、渲染上下文统一为文件内静态变量。

#include "player.hpp"

#include <opencv2/opencv.hpp>

#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <string>

// ---- 文件内静态状态：四个订阅器、四组计数器、共享渲染上下文 ----
static bag_player::Subscriber imu0_sub;   // /imu0           订阅器
static bag_player::Subscriber cam1_sub;   // /cam1/image_raw 订阅器
static bag_player::Subscriber cam0_sub;   // /cam0/image_raw 订阅器
static bag_player::Subscriber leica_sub;  // /leica/position 订阅器

static long n_imu0 = 0;    // /imu0           收到消息数
static long n_cam1 = 0;    // /cam1/image_raw 收到消息数
static long n_cam0 = 0;    // /cam0/image_raw 收到消息数
static long n_leica = 0;   // /leica/position 收到消息数
static long img_cam1 = 0;  // /cam1/image_raw 渲染图像数
static long img_cam0 = 0;  // /cam0/image_raw 渲染图像数

// 多线程共享状态：stdout 打印锁、最新帧缓存。
struct ctx_t {
    std::mutex print_mtx;
    std::mutex frame_mtx;
    std::map<std::string, cv::Mat> frames;   // 窗口名 -> 最新帧
};
static ctx_t ctx;

// ---- 各 topic 的回调函数：外部实现，直接接收该 topic 对应的消息结构 ----
static bool on_imu0(const bag_player::Imu& msg)
{
    ++n_imu0;
    std::lock_guard<std::mutex> lk(ctx.print_mtx);
    printf("t=%.9f %-16s %-28s q=[%.6f %.6f %.6f %.6f] "
           "w=[%.6f %.6f %.6f] a=[%.6f %.6f %.6f]\n",
           (double)msg.sec + (double)msg.nsec * 1e-9,
           msg.topic.c_str(), msg.data_type.c_str(),
           msg.orientation_x, msg.orientation_y, msg.orientation_z, msg.orientation_w,
           msg.angular_velocity_x, msg.angular_velocity_y, msg.angular_velocity_z,
           msg.linear_acceleration_x, msg.linear_acceleration_y, msg.linear_acceleration_z);
    fflush(stdout);
    return true;
}

static bool on_cam1(const bag_player::Image& msg)
{
    ++n_cam1;
    ++img_cam1;
    // to_cv_mat 内部完成像素解码与编码警告；空 Mat 表示不支持的编码。
    cv::Mat frame = bag_player::to_cv_mat(msg);
    if (!frame.empty()) {
        std::lock_guard<std::mutex> lk(ctx.frame_mtx);
        ctx.frames["cam1/image_raw"] = frame;
    }
    return true;
}

static bool on_cam0(const bag_player::Image& msg)
{
    ++n_cam0;
    ++img_cam0;
    // to_cv_mat 内部完成像素解码与编码警告；空 Mat 表示不支持的编码。
    cv::Mat frame = bag_player::to_cv_mat(msg);
    if (!frame.empty()) {
        std::lock_guard<std::mutex> lk(ctx.frame_mtx);
        ctx.frames["cam0/image_raw"] = frame;
    }
    return true;
}

static bool on_leica(const bag_player::PointStamped& msg)
{
    ++n_leica;
    std::lock_guard<std::mutex> lk(ctx.print_mtx);
    printf("t=%.9f %-16s %-28s point=[%.6f %.6f %.6f]\n",
           (double)msg.sec + (double)msg.nsec * 1e-9,
           msg.topic.c_str(), msg.data_type.c_str(),
           msg.point_x, msg.point_y, msg.point_z);
    fflush(stdout);
    return true;
}

int main(int argc, char** argv)
{
    if (argc > 1) {
        fprintf(stderr,
                "warning: %s takes no arguments (host/port are auto-discovered), "
                "ignoring '%s'\n", argv[0], argv[1]);
    }

    printf("subscribed    :\n");
    printf("  - /imu0\n");
    printf("  - /cam1/image_raw\n");
    printf("  - /cam0/image_raw\n");
    printf("  - /leica/position\n");
    printf("\n== receiving ==\n");

    // ---- 逐个订阅：sub.subscribe(topic, callback_func) 一步完成 ----
    if (!imu0_sub.subscribe("/imu0", on_imu0))
        return EXIT_FAILURE;

    if (!cam1_sub.subscribe("/cam1/image_raw", on_cam1)) {
        imu0_sub.disconnect();
        return EXIT_FAILURE;
    }

    if (!cam0_sub.subscribe("/cam0/image_raw", on_cam0)) {
        imu0_sub.disconnect();
        cam1_sub.disconnect();
        return EXIT_FAILURE;
    }

    if (!leica_sub.subscribe("/leica/position", on_leica)) {
        imu0_sub.disconnect();
        cam1_sub.disconnect();
        cam0_sub.disconnect();
        return EXIT_FAILURE;
    }

    // ---- 主线程：渲染最新帧并泵送 GUI 事件，直到所有后台订阅结束 ----
    // 后台线程由各 Subscriber 内部管理，这里只负责 GUI，无需 join 线程。
    while (imu0_sub.is_active() ||
           cam1_sub.is_active() ||
           cam0_sub.is_active() ||
           leica_sub.is_active()) {
        std::map<std::string, cv::Mat> snap;
        {
            std::lock_guard<std::mutex> lk(ctx.frame_mtx);
            snap = ctx.frames;
        }
        for (const auto& kv : snap) {
            if (!kv.second.empty())
                cv::imshow(kv.first, kv.second);
        }
        int key = cv::waitKey(1);
        if (key == 27) {          // ESC：提前退出，断开以解除后台接收阻塞
            imu0_sub.disconnect();
            cam1_sub.disconnect();
            cam0_sub.disconnect();
            leica_sub.disconnect();
            break;
        }
    }

    // ---- 等待后台订阅全部结束（无需手动 join 线程）----
    imu0_sub.wait();
    cam1_sub.wait();
    cam0_sub.wait();
    leica_sub.wait();
    cv::destroyAllWindows();

    // ---- 汇总统计 ----
    bool net_err = false;
    printf("\n== summary ==\n");
    printf("  %-16s : %ld\n", "/imu0", n_imu0);
    printf("  %-16s : %ld\n", "/cam1/image_raw", n_cam1);
    printf("  %-16s : %ld\n", "/cam0/image_raw", n_cam0);
    printf("  %-16s : %ld\n", "/leica/position", n_leica);

    if (!imu0_sub.clean_end())
        net_err = true;
    if (!cam1_sub.clean_end())
        net_err = true;
    if (!cam0_sub.clean_end())
        net_err = true;
    if (!leica_sub.clean_end())
        net_err = true;
    if (net_err)
        fprintf(stderr, "error: network/protocol error detected on one or more subscriptions\n");

    printf("received      : %ld messages\n", n_imu0 + n_cam1 + n_cam0 + n_leica);
    printf("images        : %ld rendered\n", img_cam1 + img_cam0);

    return net_err ? EXIT_FAILURE : EXIT_SUCCESS;
}