#ifndef VISUALIZE_H
#define VISUALIZE_H

#include <QFrame>
#include <QString>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

class QComboBox;
class QLabel;
class QPushButton;
class QTreeWidget;
class QTreeWidgetItem;

namespace bag_player {
struct net_message;
}

// Visualize：仿 ROS1 rviz 布局的可视化窗口。
//   左侧：信息列表（Name / datatype / 计数 / 信息，每条订阅为一个可折叠
//         的 Display 行，Name 可双击重命名；展开含话题下拉框）+ Add / Remove
//   右侧：3D 可视化区域（点云渲染 / 坐标轴；未启用 VTK 时退化为占位面板）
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
class Visualize : public QFrame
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

    // 收到任意类型消息：刷新元信息行计数。可在后台线程调用。
    void on_message(const bag_player::net_message& msg);

    // 收到图像消息：记录图像尺寸/编码到信息列表。可在后台线程调用。
    void on_image(const QString& topic, int width, int height, const QString& encoding);

    // 收到点坐标消息：记录坐标到信息列表。可在后台线程调用。
    void on_point(const QString& topic, double x, double y, double z);

    // 收到点云消息：把 x/y/z 数组送入右侧 3D 视图（最多 max_points 个点）。
    // 可在后台线程调用；实际渲染由主线程 flush() 完成。
    void on_pointcloud(const QString& topic,
                       const std::vector<float>& xyz,
                       size_t max_points = 1 << 18);

    // 在底部状态条显示一条状态（连接状态、错误提示等）；仅限主线程调用。
    void notify(const QString& text);

    // 手动刷新一次渲染（VTK 需要主线程调用；非 VTK 构建直接返回）。
    void refresh3D();

    // 弹出"Add Topic"子窗口：后台枚举发布端当前所有可用 topic，
    // 展示在列表里；双击某一行即调用 add_topic 加入订阅。
    void show_topic_picker();

    // 按 topic 切换到同类型的另一话题（Display 行的下拉框触发；行沿用不复建）。
    void switch_topic(QTreeWidgetItem* item, const QString& new_topic);

private:
    void build_ui();
    void flush();   // 主线程：把跨线程缓冲同步到 UI 与 3D 视图

    QString status_format_count(long n) const;

    // 左侧信息列表（左栏布局自上而下：Add / Remove 按钮 + 列表 + 状态条）
    QTreeWidget* tree_ = nullptr;
    QPushButton* add_btn_ = nullptr;
    QPushButton* remove_btn_ = nullptr;
    QLabel* status_label_ = nullptr;   // 底部单行状态反馈（每次覆盖，不塞入列表）

    // rviz 风格 Display 行相关的私有辅助（仅主线程调用）：
    QTreeWidgetItem* make_display_item(const QString& topic, const std::string& data_type); // 建可折叠行（含话题下拉子行）
    QComboBox* combo_of(QTreeWidgetItem* item) const;              // 取某 Display 行绑定的下拉框
    void populate_combo(QTreeWidgetItem* item, const std::string& type);  // 填同类型 topic 列表
    void refresh_combos();                                         // 扫描结果更新后刷新全部下拉
    void launch_subscribe(const QString& topic);                   // 后台订阅公共部分（add/switch 复用）

    // 右侧 3D 视图（pimpl 隐藏 VTK 类型，便于无 VTK 构建）
    class ThreeDView;
    std::unique_ptr<ThreeDView> view3d_;

    // 每个已添加话题的数据行（Key = topic 字符串）。后台线程只比较
    // 字符串与写 count/last_info/data_type，不触碰 Qt 对象。
    struct RowInfo {
        QTreeWidgetItem* item = nullptr;   // 主线程专用：对应左侧列表行
        long count = 0;
        std::string data_type;             // 消息到达后自动识别的类型（如 sensor_msgs/Imu）
        std::string last_info;             // 最新一条消息的附加信息（尺寸/点数/坐标等）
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
    std::vector<float> cloud_pending_;   // 最新点云 xyz 交错存放
    std::vector<float> cloud_snap_;      // flush 快照：仅主线程访问
    bool cloud_dirty_ = false;
};

#endif // VISUALIZE_H