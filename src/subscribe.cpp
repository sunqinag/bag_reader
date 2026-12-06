// bag_subscriber (订阅端) - 通过 TCP 订阅发布端数据并输出/可视化。
//
// 职责：不接触任何 bag 文件，只通过 TCP 连接发布端（bag_reader）。
// 完全模仿 ROS1 的订阅写法：
//   Subscriber sub;                       // ① 先建订阅器
//   sub.subscribe(topic, callback_func);  // ② 一步完成订阅
// callback_func 为外部实现的回调函数。subscribe 根据回调参数类型自动把原始
// net_message 解码为对应的消息结构：
//   callback_imu0(const Imu&)           -> /imu/data                 (sensor_msgs/Imu)
//   callback_cam1(const Image&)         -> /zed2/camera/left/image_raw  (sensor_msgs/Image)
//   callback_cam0(const Image&)         -> /zed2/camera/right/image_raw (sensor_msgs/Image)
//   callback_leica(const PointStamped&) -> /leica/position            (geometry_msgs/PointStamped)
//   callback_cloud(const PointCloud2&)  -> /velodyne_points           (sensor_msgs/PointCloud2)
// subscribe 内部自动完成 TCP 握手 + 后台接收线程 + 消息缓存 + 解码 + 回调派发，
// 调用方无需创建/join 任何线程，等待须用 sub.wait()。
//
//   - 图像 topic 用 OpenCV 可视化
//   - 点云 topic 转为 pcl::PointCloud<pcl::PointXYZ> 后用 PCLVisualizer 实时渲染
//   - 其余 topic 打印消息元信息 + 结构字段
//
// Usage:
//   bag_subscriber
//
// 无需端口/主机参数：自动连接本机发布端（host 与端口均由 Subscriber 内部发现），
// 端口号从 11411 起逐端口探测握手定位，全程无需人为配置。
// 点云订阅话题固定为 /velodyne_points，同四个固定话题一样采用显式写法；
// 点数据按 PointField 布局解析成 pcl::PointCloud<pcl::PointXYZ>，并在
// PCL 查看器窗口中实时显示（需编译时启用 PCL + VTK，见 CMakeLists 中
// BAG_PLAYER_HAVE_PCL_VIZ）。
//
// 本文件是多个话题的显式 demo：不借助结构体/数组/循环/包装函数，直接在
// main 里逐个调用 sub.subscribe(topic, callback_func) 完成订阅。
// 由于回调是外部自由函数，订阅器、计数器、渲染上下文统一为文件内静态变量。

#include "player.hpp"

#include <opencv2/opencv.hpp>

#ifdef BAG_PLAYER_HAVE_PCL_VIZ
#include <pcl/visualization/pcl_visualizer.h>
#endif

#include <cstdio>
#include <cstdlib>
#include <cfloat>
#include <map>
#include <mutex>
#include <string>

// ---- 文件内静态状态：四个固定订阅器、计数器、共享渲染上下文 ----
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
static bool callback_imu0(const bag_player::Imu& msg)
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

static bool callback_cam1(const bag_player::Image& msg)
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

static bool callback_cam0(const bag_player::Image& msg)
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

static bool callback_leica(const bag_player::PointStamped& msg)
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

// ---- 点云订阅与渲染状态（仅当编译时启用 PCL + VTK）----
#ifdef BAG_PLAYER_HAVE_PCL_VIZ

// 点云也采用显式写法：一个静态订阅器 + 一个静态查看器。
static bag_player::Subscriber cloud_sub;        // 点云话题订阅器
static pcl::visualization::PCLVisualizer::Ptr cloud_viewer;  // 仅主线程使用
static pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_latest;     // 后台线程写、主线程读
static std::mutex cloud_mtx;                     // cloud_latest 的访问锁
static long n_cloud = 0;                         // 收到点云消息数
static bool cloud_framed = false;                // 首帧有效点云是否已对准视角

// 点云回调：msg 已由 decode 自动解析为 PointCloud2；这里按 PointField 布局
// 提取 XYZ 并转成 pcl::PointCloud<pcl::PointXYZ>，交给主线程的查看器更新。
static bool callback_cloud(const bag_player::PointCloud2& msg)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr converted(new pcl::PointCloud<pcl::PointXYZ>);
    size_t pts = bag_player::to_pcl_cloud(msg, *converted);
    {
        std::lock_guard<std::mutex> lk(cloud_mtx);
        cloud_latest.swap(converted);
    }

    ++n_cloud;
    {
        std::lock_guard<std::mutex> lk(ctx.print_mtx);
        // 打印解析出的有效点数 + XYZ 坐标范围（帮助判断视角/坐标异常）
        if (pts == 0) {
            printf("t=%.9f %-16s %-28s points=%zu (total=%u)\n",
                   (double)msg.sec + (double)msg.nsec * 1e-9,
                   msg.topic.c_str(), msg.data_type.c_str(), pts,
                   (unsigned)(msg.height * msg.width));
        } else {
            float mn[3] = {FLT_MAX, FLT_MAX, FLT_MAX};
            float mx[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
            const pcl::PointCloud<pcl::PointXYZ>& cl = *cloud_latest;
            for (size_t i = 0; i < cl.size(); ++i) {
                const float px = cl[i].x, py = cl[i].y, pz = cl[i].z;
                if (px < mn[0]) mn[0] = px;
                if (py < mn[1]) mn[1] = py;
                if (pz < mn[2]) mn[2] = pz;
                if (px > mx[0]) mx[0] = px;
                if (py > mx[1]) mx[1] = py;
                if (pz > mx[2]) mx[2] = pz;
            }
            printf("t=%.9f %-16s %-28s points=%zu "
                   "xyz=[%.2f %.2f %.2f]~[%.2f %.2f %.2f]\n",
                   (double)msg.sec + (double)msg.nsec * 1e-9,
                   msg.topic.c_str(), msg.data_type.c_str(), pts,
                   mn[0], mn[1], mn[2], mx[0], mx[1], mx[2]);
        }
        fflush(stdout);
    }
    return true;
}

#endif // BAG_PLAYER_HAVE_PCL_VIZ

// ---- 工具：统一断开 / 活跃判断 / 等待，供错误处理与收尾复用 ----
static void disconnect_all()
{
    imu0_sub.disconnect();
    cam1_sub.disconnect();
    cam0_sub.disconnect();
    leica_sub.disconnect();
#ifdef BAG_PLAYER_HAVE_PCL_VIZ
    cloud_sub.disconnect();
#endif
}

static bool any_active()
{
    bool active = imu0_sub.is_active() ||
                  cam1_sub.is_active() ||
                  cam0_sub.is_active() ||
                  leica_sub.is_active();
#ifdef BAG_PLAYER_HAVE_PCL_VIZ
    if (cloud_sub.is_active())
        active = true;
#endif
    return active;
}

static void wait_all()
{
    imu0_sub.wait();
    cam1_sub.wait();
    cam0_sub.wait();
    leica_sub.wait();
#ifdef BAG_PLAYER_HAVE_PCL_VIZ
    cloud_sub.wait();
#endif
}

int main()
{
    printf("subscribed    :\n");
    printf("  - /imu/data\n");
    printf("  - /zed2/camera/left/image_raw\n");
    printf("  - /zed2/camera/right/image_raw\n");
    printf("  - /leica/position\n");
#ifdef BAG_PLAYER_HAVE_PCL_VIZ
    printf("  - /velodyne_points (PCL viewer)\n");
#else
    printf("  - /velodyne_points (PCL viewer: not built)\n");
#endif
    printf("\n== receiving ==\n");

#ifndef BAG_PLAYER_HAVE_PCL_VIZ
    // 编译时未启用 PCL + VTK 时，点云话题无法订阅（仅行为降级，不影响其它话题）。
    fprintf(stderr, "warning: point cloud support not built into this binary"
                    " (PCL/VTK not found at build time); /velodyne_points skipped\n");
#endif

    // ---- 逐个订阅：sub.subscribe(topic, callback_func) 一步完成 ----
    if (!imu0_sub.subscribe("/imu/data", callback_imu0))
        return EXIT_FAILURE;

    if (!cam1_sub.subscribe("/zed2/camera/left/image_raw", callback_cam1)) {
        disconnect_all();
        wait_all();
        return EXIT_FAILURE;
    }

    if (!cam0_sub.subscribe("/zed2/camera/right/image_raw", callback_cam0)) {
        disconnect_all();
        wait_all();
        return EXIT_FAILURE;
    }

    if (!leica_sub.subscribe("/leica/position", callback_leica)) {
        disconnect_all();
        wait_all();
        return EXIT_FAILURE;
    }

#ifdef BAG_PLAYER_HAVE_PCL_VIZ
    // 点云也走显式写法：subscribe(topic, callback_cloud) 一步订阅，与上方四个话题对称。
    // 先建查看器再订阅，保证回调触发时窗口已就绪；PCLVisualizer 只能由
    // 创建它的线程（本主线程）操作。
    cloud_viewer.reset(new pcl::visualization::PCLVisualizer("/velodyne_points"));
    cloud_viewer->setBackgroundColor(0.05, 0.05, 0.05);
    cloud_latest.reset(new pcl::PointCloud<pcl::PointXYZ>());
    cloud_viewer->addPointCloud<pcl::PointXYZ>(cloud_latest, "cloud");
    cloud_viewer->setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud");
    cloud_viewer->initCameraParameters();

    if (!cloud_sub.subscribe("/velodyne_points", callback_cloud)) {
        disconnect_all();
        wait_all();
        return EXIT_FAILURE;
    }
#endif

    // ---- 主线程：渲染最新帧/点云并泵送 GUI 事件，直到所有后台订阅结束 ----
    // 后台线程由各 Subscriber 内部管理，这里只负责 GUI，无需 join 线程。
    bool quit = false;
    while (!quit && any_active()) {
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
        if (key == 27)          // ESC：提前退出
            quit = true;

#ifdef BAG_PLAYER_HAVE_PCL_VIZ
        pcl::PointCloud<pcl::PointXYZ>::Ptr latest;
        {
            std::lock_guard<std::mutex> lk(cloud_mtx);
            latest = cloud_latest;
        }
        // 仅当拿到新数据时才刷新查看器内容
        if (latest && !latest->empty()) {
            cloud_viewer->updatePointCloud<pcl::PointXYZ>(latest, "cloud");
            if (!cloud_framed) {
                // 首帧有效点云数据进入查看器后，再重置视角对准数据包围盒
                cloud_viewer->resetCamera();
                // 显式放宽 near/far 裁剪面，避免范围大的点云被裁掉
                cloud_viewer->setCameraClipDistances(0.01, 10000.0);
                cloud_framed = true;
            }
        }
        cloud_viewer->spinOnce(5);
        if (cloud_viewer->wasStopped())   // 点云窗口被用户关闭也视为退出
            quit = true;
#endif
    }

    // ---- 断开并等待后台订阅全部结束（无需手动 join 线程）----
    disconnect_all();
    wait_all();
    cv::destroyAllWindows();

    // ---- 汇总统计 ----
    bool net_err = false;
    printf("\n== summary ==\n");
    printf("  %-16s : %ld\n", "/imu/data", n_imu0);
    printf("  %-16s : %ld\n", "/zed2/camera/left/image_raw", n_cam1);
    printf("  %-16s : %ld\n", "/zed2/camera/right/image_raw", n_cam0);
    printf("  %-16s : %ld\n", "/leica/position", n_leica);
#ifdef BAG_PLAYER_HAVE_PCL_VIZ
    printf("  %-16s : %ld\n", "/velodyne_points", n_cloud);
    if (!cloud_sub.clean_end())
        net_err = true;
#endif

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

    long total = n_imu0 + n_cam1 + n_cam0 + n_leica;
#ifdef BAG_PLAYER_HAVE_PCL_VIZ
    total += n_cloud;
#endif
    printf("received      : %ld messages\n", total);
    printf("images        : %ld rendered\n", img_cam1 + img_cam0);

    return net_err ? EXIT_FAILURE : EXIT_SUCCESS;
}