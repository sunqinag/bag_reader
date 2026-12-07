#ifndef VISUALIZE_H
#define VISUALIZE_H

#include <QImage>
#include <QMainWindow>
#include <QString>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

class PlotChart;
class QComboBox;
class QDockWidget;
class QEvent;
class QLabel;
class QPushButton;
class QSplitter;
class QTimer;
class QTreeWidget;
class QTreeWidgetItem;
class QWidget;

namespace bag_player {
struct net_message;
}

// Visualize：仿 ROS1 rviz 布局的可视化窗口（直接继承 QMainWindow，以 dock
// 面板的方式承载图像显示，保证浮动/停靠行为与 rviz 一致）。
//   左侧：信息列表（Name / datatype / 计数 / 信息，每条订阅为一个可折叠
//         的 Display 行，Name 可双击重命名；展开含话题下拉框）+ Add / Remove
//   右侧：3D 可视化区域（点云渲染 / 坐标轴；未启用 VTK 时退化为占位面板）
//   图像：每个 sensor_msgs/Image 订阅对应一个 QDockWidget，可拖动停靠到
//         上/下/左/右边缘或脱出浮动，不占用左栏固定区域。
//
// 话题来源：
//   1) 启动命令行参数（每个参数即一个要订阅的话题）：
//      rviz /imu0 /cam1/image_raw /velodyne_points
//   2) Add 按钮：弹出子窗口列出发布端当前所有 topic，
//      双击某行即把该 topic 加入订阅列表（运行时枚举，不修改协议）
//   Remove 按钮：选中列表行后将其从列表移除并断开订阅。
//   消息类型在其数据到达时自动识别（net_message.data_type + Subscriber::decode），
//   无需用户预选类型。
//
// 线程模型：Subscriber 后台回调运行在接收线程，on_* 只写互斥锁保护的缓冲
// （不触碰任何 Qt 对象）；构造时创建的 QTimer 在主线程周期调用 flush()，
// 把缓冲同步到 QTreeWidget 与 VTK 渲染器。订阅连接本身也在独立线程中进行，
// 保证 GUI 事件循环立即运行、窗口立即弹出。
// 注意：嵌套的 QMainWindow 作为子控件会导致中央布局失效（界面白板），
// 因此本类自身即顶层 QMainWindow。
class Visualize : public QMainWindow
{
    Q_OBJECT
public:
    explicit Visualize(QWidget* parent = nullptr);
    ~Visualize() override;

    // 添加一个话题订阅：topic 为话题名。消息类型不在此指定，
    // 数据到达后按 net_message.data_type 自动识别并解码。
    // 重复添加忽略；订阅在后台线程中进行。
    void add_topic(const QString& topic);

    // 按 topic 名移除已添加的订阅（断开连接并删除列表行）。
    void remove_topic(const QString& topic);

    // 清除所有订阅的统计数据（计数 / Info）与图像显示（帧区变黑图），
    // 仅保留订阅配置（Display 行、话题绑定、图像窗口结构）。
    void reset_stats();

    // 收到任意类型消息：刷新元信息行计数。可在后台线程调用。
    void on_message(const bag_player::net_message& msg);

    // 收到图像消息：记录图像尺寸/编码到信息列表。可在后台线程调用。
    void on_image(const QString& topic, int width, int height, const QString& encoding);

    // 收到图像像素帧（RGBA8，与 topic 的背景线程解码产物）：作为该话题
    // 图像窗口的最新一帧缓存，主线程 flush() 负责显示。可在后台线程调用。
    void on_image_frame(const QString& topic, int width, int height,
                        std::vector<char> rgba8);

    // 收到点坐标消息：记录坐标到信息列表。可在后台线程调用。
    void on_point(const QString& topic, double x, double y, double z);

    // 收到 IMU 消息：把四元数/角速度/线性加速度写入该行详情，
    // 展开的 Imu 详情子行实时显示数值；同时把各分量压入 Plot 采样缓冲
    // （折线图跨线程数据源）。sec/nsec 为消息 ROS 时间戳。
    // 可在后台线程调用。
    void on_imu(const QString& topic,
                double ox, double oy, double oz, double ow,
                double ax, double ay, double az,
                double lx, double ly, double lz,
                uint64_t sec, uint64_t nsec);

    // 收到点云消息：把 x/y/z 与每点强度/颜色送入右侧 3D 视图
    // （最多 max_points 个点）。intensity/rgba 与有效点一一对应；
    // 无对应字段时 intensity 置 NaN、rgba 置 0。可在后台线程调用；
    // 实际渲染由主线程 flush() 完成。
    void on_pointcloud(const QString& topic,
                       const std::vector<float>& xyz,
                       const std::vector<float>& intensity,
                       const std::vector<uint32_t>& rgba,
                       size_t max_points = 1 << 18);

    // 在底部状态条显示一条状态（连接状态、错误提示等）；仅限主线程调用。
    void notify(const QString& text);

    // 手动刷新一次渲染（VTK 需要主线程调用；非 VTK 构建直接返回）。
    void refresh3D();

    // 弹出"Add Topic"子窗口：后台枚举发布端当前所有可用 topic，
    // 展示在列表里；双击某一行即调用 add_topic 加入订阅。
    void show_topic_picker();

    // 添加一个 Plot 折线图浮动窗口（Add 弹窗 → Add Widget → Plot）。
    // 默认停靠位置与图像窗口一致（左下角停靠区），可拖动/浮动。
    void add_plot(const QString& title = QStringLiteral("Plot"));

    // 按 topic 切换到同类型的另一话题（Display 行的下拉框触发；行沿用不复建）。
    void switch_topic(QTreeWidgetItem* item, const QString& new_topic);

private:
    void build_ui();
    void flush();   // 主线程：把跨线程缓冲同步到 UI 与 3D 视图

protected:
    // 图像窗口 resize 时按新尺寸重新缩放当前帧
    bool eventFilter(QObject* obj, QEvent* ev) override;

private:

    QString status_format_count(long n) const;

    // 左侧信息列表（左栏布局自上而下：Add / Remove 按钮 + 列表 + 状态条）
    QTreeWidget* tree_ = nullptr;
    QPushButton* add_btn_ = nullptr;
    QPushButton* remove_btn_ = nullptr;
    QPushButton* reset_btn_ = nullptr;   // 清除统计信息与图像显示，保留订阅配置
    QLabel* status_label_ = nullptr;   // 底部单行状态反馈（每次覆盖，不塞入列表）

    // 本类自身即顶层 QMainWindow：中央值为 3D 视图；左侧停靠"Displays"信息
    // 列表面板，其下方（同列，左下角）默认停靠各图像面板。任一图像面板
    // 都可拖动到上/下/左/右嵌入或脱出浮动，不占用中央 3D 区域。
    QDockWidget* displays_dock_ = nullptr;   // 左侧信息列表（Displays 面板）
    QDockWidget* last_image_dock_ = nullptr;   // 最近创建/加入的图像 dock

    // 图像窗口（仅主线程访问）。每个 sensor_msgs/Image 订阅对应一个窗口，
    // 左上角有关闭按钮：点击后关闭该窗口并移除对应订阅。
    struct ImageView {
        QWidget* panel = nullptr;      // 图像窗口（帧显示区）
        QDockWidget* dock = nullptr;   // 承载 panel 的可浮动停靠面板
        QLabel* image_label = nullptr; // 帧显示区
        QLabel* title_label = nullptr; // 单层标题栏中的话题名（retarget 时同步）
        QImage last_frame;             // 最近一帧（resize 重缩放用）
        QString topic;                 // 当前绑定话题
    };
    std::map<std::string, ImageView> image_views_;

    // 跨线程图像帧缓冲：接收线程写（on_image_frame），主线程 flush 读。
    struct ImageFrame {
        int width = 0;
        int height = 0;
        bool valid = false;
        std::vector<char> rgba;        // RGBA8 像素（后台线程已解码）
    };
    std::map<std::string, ImageFrame> image_pending_;

    // 图像窗口辅助（仅主线程调用）：
    void ensure_image_view(const QString& topic);     // 无可建，有则幂等
    void close_image_view(const QString& topic);      // 关窗（不区分触发源）
    void retarget_image_view(const QString& old_topic,
                             const QString& new_topic);  // 下拉切换时重绑定
    void paint_image(ImageView& view, bool smooth = false); // 按 label 尺寸缩放显示当前帧

    // 拖动分隔条 / 拉伸窗口时 Resize 高频触发：实时跟手用快速缩放（flush 中），
    // 停顿 250ms 后由该定时器对所有图像窗口做一次平滑精修。
    QTimer* image_smooth_timer_ = nullptr;

    // ---- Plot 折线图窗口（Add Widget 添加，仿图像窗口：可停靠/浮动）----
    struct PlotView {
        QWidget* panel       = nullptr;   // 面板（标题栏 + 折线图区）
        QDockWidget* dock    = nullptr;   // 承载 panel 的可浮动停靠面板
        PlotChart*  chart    = nullptr;   // 折线图控件（cpp 内定义）
        QString title;                    // 唯一标题（Plot / Plot 2 / …）
    };
    std::vector<PlotView> plot_views_;
    QDockWidget* last_plot_dock_ = nullptr;   // 最近创建/加入的 Plot dock

    // 折线图辅助（仅主线程调用）：
    void close_plot_view(const QString& title);   // 关闭 Plot 窗口（无订阅可拆）

    // rviz 风格 Display 行相关的私有辅助（仅主线程调用）：
    QTreeWidgetItem* make_display_item(const QString& topic, const std::string& data_type); // 建可折叠行（含话题下拉子行）
    QComboBox* combo_of(QTreeWidgetItem* item) const;              // 取某 Display 行绑定的下拉框
    void populate_combo(QTreeWidgetItem* item, const std::string& type);  // 填同类型 topic 列表
    void refresh_combos();                                         // 扫描结果更新后刷新全部下拉
    void ensure_color_row(QTreeWidgetItem* item);                  // PointCloud2 行的 Color Transformer 下拉
    void ensure_imu_row(QTreeWidgetItem* item,
                       const QString& orient, const QString& ang, const QString& acc);  // Imu 三个数值子行（幂等刷新）
    void launch_subscribe(const QString& topic);                   // 后台订阅公共部分（add/switch 复用）
    void clear_plot_topic(const QString& topic);   // 新一轮播放开始：清掉该话题旧曲线样本（PlotChart 仅主线程访问）

    // 右侧 3D 视图（pimpl 隐藏 VTK 类型，便于无 VTK 构建）
    class ThreeDView;
    std::unique_ptr<ThreeDView> view3d_;

    // 界面外观主题：true = 深色美化版（默认），false = 系统原版。
    // 经 Theme 菜单切换并写入配置文件（键 ui/theme_dark），启动时恢复。
    bool dark_theme_ = true;
    void set_theme(bool dark);

    // 每个已添加话题的数据行（Key = topic 字符串）。后台线程只比较
    // 字符串与写 count/last_info/data_type，不触碰 Qt 对象。
    struct RowInfo {
        QTreeWidgetItem* item = nullptr;   // 主线程专用：对应左侧列表行
        long count = 0;
        std::string data_type;             // 消息到达后自动识别的类型（如 sensor_msgs/Imu）
        std::string last_info;             // 最新一条消息的附加信息（尺寸/点数/坐标等）
        std::string imu_orient;            // Imu 四元数 (x,y,z,w)
        std::string imu_ang;               // Imu 角速度 (x,y,z) rad/s
        std::string imu_acc;               // Imu 线性加速度 (x,y,z) m/s^2
        std::string color_transformer = "FlatColor";  // PointCloud2 着色方式（Color Transformer 下拉）
        int size_pixels = 2;       // Size (Pixels)：点渲染大小（vtk 像素）
        double size_m = 0.0;       // Size (m)：>0 时按距离换算像素，0 表示禁用
        float color_r = 0.85f;     // FlatColor 纯色的 RGB（Color 选项）
        float color_g = 0.62f;
        float color_b = 0.20f;
    };
    std::map<std::string, RowInfo> rows_;

    // 最近一次扫描到的发布端可用 topic 列表（topic -> datatype）。
    // 用于给下拉框填充"同类型的其他话题"；仅主线程读写（mtx_ 保护）。
    std::map<std::string, std::string> available_topics_;

    // 订阅绑定（cpp 内完整定义）：持有 Subscriber 生命周期。
    // 用 shared_ptr 管理：后台订阅线程持有副本引用，调用 remove_topic 后
    // subs_ 先释放引用，订阅线程完成后 Subscriber 才最终析构，避免悬垂。
    class Subscription;
    std::vector<std::shared_ptr<Subscription>> subs_;

    // 跨线程缓冲：接收线程（Subscriber 回调）写，主线程（Qt 事件循环）读。
    std::mutex mtx_;

    // 跨线程 PointCloud2 缓冲：每个话题各自一份。此前用单份缓冲共享，
    // 两个订阅话题消息交替到达时互相覆盖，flush 整屏交替渲染 -> 闪烁；
    // 现在各话题独立缓存、渲染时叠加显示，互不干扰。
    struct PendingCloud {
        bool dirty = false;
        std::vector<float> xyz;        // 交错 x,y,z
        std::vector<float> intensity;  // 与有效点同序的强度（无字段时为 NaN）
        std::vector<uint32_t> rgba;    // 与有效点同序的打包颜色（无字段时为 0）
        std::string transformer;       // 该话题当前着色方式（随下拉同步）
    };
    std::map<std::string, PendingCloud> cloud_pending_;

    // 跨线程 IMU 采样缓冲（Plot 折线图数据源，仿 PlotJuggler 拖拽绘图）。
    // key = 话题 -> 字段名（如 "angular_velocity.x"）-> 样本队列；
    // 每个样本为 (时间秒, 值)，后台线程 on_imu 追加，主线程 flush 取走
    // 后按字段喂给各 PlotChart 曲线。字段组分量：
    //   orientation(x/y/z/w) / angular_velocity(x/y/z) / linear_acceleration(x/y/z)
    static constexpr size_t kPlotFieldCap = 2048;   // 单字段缓冲上限（超标丢弃最旧）
    std::map<std::string,
             std::map<std::string, std::vector<std::pair<double, double>>>>
        plot_sample_pending_;
};

#endif // VISUALIZE_H