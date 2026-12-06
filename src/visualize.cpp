// rviz (visualize) - 仿 ROS1 rviz 的双栏可视化程序。
//
// 布局（与 rviz 一致）：
//   左半：信息列表 QTreeWidget（每条订阅 = 一个可折叠 Display 行，
//         行上显示 Name（可双击重命名）/ datatype / 计数 / 信息；
//         展开后是话题下拉框，列出同类型的所有可用 topic，可一键切换）
//         + 顶部 Add / Remove 按钮
//   右半：3D 视图   QVTKOpenGLNativeWidget 内嵌 VTK 渲染器，渲染点云与坐标轴
//
// 话题来源：
//   - 启动命令行位置参数（纯词 CLI、无默认订阅），例如：
//       rviz /imu0 /cam1/image_raw /velodyne_points
//   - Add 按钮：弹出子窗口，列出发布端当前所有可用 topic（复用空订阅握手，
//     不修改协议），双击一行即加入订阅列表
//   Remove 按钮：选中列表行点 "Remove" 断开并移除该订阅。
//   消息类型由每条消息自带的 data_type 字段自动识别后解码，无需预选。
//   "同类型切换"下拉框的数据来自最近一次扫描结果（available_topics_），
//   类型在首条消息到达后自动识别，届时该行下拉框自动填充可用列表。
//
// 数据通路（与 rviz 的 MessageProcessingQueue 思路一致）：
//   Subscriber 后台回调 -> on_*() 只写互斥锁保护的缓冲
//   -> Visualize 内部 QTimer（主线程）周期 flush() -> QTreeWidget + VTK 渲染器
// 保证 Qt/VTK 对象只在主线程被触碰。
//
// 依赖：Qt6（Widgets + OpenGLWidgets）必需；VTK GUISupportQt 可选
// （未检出时右侧退化为占位面板，界面框架仍可用）；PCL 可选
// （未检出时 PointCloud2 话题可订阅但无法转成 3D 点云）。

#include "visualize.h"

#include "player.hpp"

#include <QApplication>
#include <QColor>
#include <QComboBox>
#include <QDialog>
#include <QDockWidget>
#include <QEvent>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QImage>
#include <QLabel>
#include <QMainWindow>
#include <QMetaObject>
#include <QPixmap>
#include <QPushButton>
#include <QSizePolicy>
#include <QSplitter>
#include <QTimer>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>

#include <algorithm>
#include <cstddef>
#include <functional>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#ifdef BAG_PLAYER_HAVE_VTK_VIZ
#include <QSurfaceFormat>
#include <QVTKOpenGLNativeWidget.h>
#include <vtkActor.h>
#include <vtkAxesActor.h>
#include <vtkCellArray.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>
#include <vtkRenderWindow.h>
#endif

// ==========================================================================
// Visualize::ThreeDView —— 右侧 3D 可视化区域。
// 定义在 pimpl 中，隐藏 VTK 类型，保证无 VTK 构建仍能编译本文件其余部分。
// ==========================================================================
class Visualize::ThreeDView : public QWidget
{
public:
    explicit ThreeDView(QWidget* parent = nullptr) : QWidget(parent)
    {
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
        // 与 rviz 同技术栈：QVTKOpenGLNativeWidget + vtkRenderer
        view_ = new QVTKOpenGLNativeWidget(this);
        renderer_->SetBackground(0.10, 0.10, 0.11);
        win_->AddRenderer(renderer_);
        view_->setRenderWindow(win_);

        // 点云数据对象
        poly_->SetPoints(points_);
        poly_->SetVerts(cells_);
        mapper_->SetInputData(poly_);
        actor_->SetMapper(mapper_);
        actor_->GetProperty()->SetPointSize(2);
        actor_->GetProperty()->SetColor(0.85, 0.62, 0.20);  // LiDAR 暖色调
        renderer_->AddActor(actor_);

        // 坐标轴（仿 rviz 的 Axes 显示）
        axes_->SetTotalLength(5.0, 5.0, 5.0);
        axes_->SetCylinderRadius(0.02);
        renderer_->AddActor(axes_);

        // 初始空场景相机动效：等首个点云到来后再 ResetCamera
        renderer_->ResetCamera();
#endif

        // 无 VTK 时退化为占位面板
        placeholder_ = new QLabel(this);
        placeholder_->setAlignment(Qt::AlignCenter);
        placeholder_->setText(QStringLiteral("3D view\n(VTK not built)"));
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
        placeholder_->hide();
#endif
    }

    // 更新点云（主线程调用）。xyz 为交错 x,y,z 数组，可为空。
    void set_cloud(const std::vector<float>& xyz)
    {
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
        const vtkIdType n = (vtkIdType)(xyz.size() / 3);
        points_->SetNumberOfPoints(n);
        for (vtkIdType i = 0; i < n; ++i)
            points_->InsertPoint(i, xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
        cells_->Reset();
        cells_->InsertNextCell(n);
        for (vtkIdType i = 0; i < n; ++i)
            cells_->InsertCellPoint(i);
        poly_->Modified();
        win_->Render();

        if (n > 0 && !framed_) {
            // 首帧点云进入后调整相机对准包围盒
            renderer_->ResetCamera();
            renderer_->ResetCameraClippingRange();
            framed_ = true;
        }
#endif
    }

    void refresh()
    {
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
        if (win_)
            win_->Render();
#endif
    }

private:
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
    QVTKOpenGLNativeWidget*                 view_ = nullptr;
    vtkNew<vtkGenericOpenGLRenderWindow>    win_;
    vtkNew<vtkRenderer>                     renderer_;
    vtkNew<vtkPoints>                       points_;
    vtkNew<vtkCellArray>                    cells_;
    vtkNew<vtkPolyData>                     poly_;
    vtkNew<vtkPolyDataMapper>               mapper_;
    vtkNew<vtkActor>                        actor_;
    vtkNew<vtkAxesActor>                    axes_;
    bool                                    framed_ = false;
#endif
    QLabel* placeholder_ = nullptr;
};

// ==========================================================================
// Visualize 的订阅绑定：持有一个 Subscriber + 对应话题。
// Subscriber 不可移动/复制，因此通过 shared_ptr 存放在堆上：
//   - 后台订阅线程持有 shared_ptr 副本，subscribe() 返回前对象必然存活
//   - remove_topic() 从 subs_ 移除引用；后台线程完成订阅后引用释放，
//     Subscriber 才析构（析构内部会 disconnect + 汇合接收线程）
// ==========================================================================
class Visualize::Subscription
{
public:
    bag_player::Subscriber sub;   // 注意：Subscriber 非移动、非拷贝
    std::string topic;
};

// 顶层文件内对象指针：订阅线程的回调通过它访问 Visualize 实例。
// 用原子指针：事件回调先判空（窗口关闭后置 null），避免悬垂访问。
static std::atomic<Visualize*> g_vis{nullptr};

// ==========================================================================
// TopicPickerDialog —— Add 按钮弹出的子窗口：列出发布端当前所有可用 topic。
// 枚举（空订阅握手）在后台线程完成（见 Visualize::show_topic_picker），
// 本对话框只展示结果；双击某一行即把该 topic 加入主窗口订阅列表并关闭。
// ==========================================================================
class TopicPickerDialog : public QDialog
{
public:
    // subscribed：当前已在订阅列表中的话题（置灰不可重复添加）。
    TopicPickerDialog(const std::vector<std::pair<std::string, std::string>>& topics,
                      const std::set<std::string>& subscribed,
                      QWidget* parent = nullptr)
        : QDialog(parent)
    {
        setWindowTitle(QStringLiteral("Add Topic"));
        resize(460, 540);

        QVBoxLayout* lay = new QVBoxLayout(this);

        QTreeWidget* tree = new QTreeWidget(this);
        tree->setColumnCount(2);
        tree->setHeaderLabels({QStringLiteral("Topic"), QStringLiteral("Datatype")});
        tree->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
        tree->header()->setSectionResizeMode(1, QHeaderView::Stretch);
        tree->setRootIsDecorated(false);
        tree->setAlternatingRowColors(true);
        for (const auto& kv : topics) {
            QTreeWidgetItem* it = new QTreeWidgetItem(tree);
            it->setText(0, QString::fromStdString(kv.first));
            it->setText(1, QString::fromStdString(kv.second));
            if (subscribed.count(kv.first)) {   // 已订阅：置灰不可重复添加
                it->setDisabled(true);
                it->setForeground(0, QColor(Qt::gray));
                it->setForeground(1, QColor(Qt::gray));
            }
        }
        lay->addWidget(tree, 1);

        QLabel* hint = new QLabel(
            QStringLiteral("Double-click a topic to add it to the list."), this);
        hint->setAlignment(Qt::AlignCenter);
        lay->addWidget(hint);

        QPushButton* close_btn = new QPushButton(QStringLiteral("Close"), this);
        lay->addWidget(close_btn, 0, Qt::AlignRight);
        connect(close_btn, &QPushButton::clicked, this, &QDialog::accept);

        connect(tree, &QTreeWidget::itemDoubleClicked, this,
                [this](QTreeWidgetItem* item, int) {
                    if (!item || item->isDisabled())
                        return;   // 已订阅的话题：置灰不可再加
                    Visualize* v = g_vis.load(std::memory_order_relaxed);
                    if (v)
                        v->add_topic(item->text(0));
                    accept();
                });
    }
};

// ==========================================================================
// 运行时消息分派：主题订阅后消息类型未知，等数据到达时按 net_message 携带的
// data_type 自动识别，再调用 Subscriber::decode 解出具体结构体后分发给
// on_image / on_point / on_pointcloud。这样既不需要用户在界面预选类型，
// 也能直接使用 std::function 捕获式回调（绕开 subscribe 模板对
// 无捕获函数指针的限制），无需 RTTI 或编译期模板分发。
// ==========================================================================
// 像素解码：to_cv_mat 统一输出 BGR/BGRA/灰度布局，这里再规一化为 RGBA8
// 缓冲交给 on_image_frame（后台线程）缓存，主线程 flush 才转 QImage。
// 空 Mat / 不支持的通道数（如 yuv422 2 通道）直接跳过渲染。
static void push_image_rgba(Visualize* v, const bag_player::Image& m)
{
    cv::Mat frame = bag_player::to_cv_mat(m);
    if (frame.empty())
        return;
    cv::Mat conv;
    switch (frame.channels()) {
        case 1:  cv::cvtColor(frame, conv, cv::COLOR_GRAY2RGBA); break;
        case 3:  cv::cvtColor(frame, conv, cv::COLOR_BGR2RGBA); break;
        case 4:  cv::cvtColor(frame, conv, cv::COLOR_BGRA2RGBA); break;
        default: return;
    }
    if (!conv.isContinuous())
        conv = conv.clone();
    std::vector<char> bytes((const char*)conv.data,
                            (const char*)conv.data +
                                (size_t)conv.total() * (size_t)conv.channels());
    v->on_image_frame(QString::fromStdString(m.topic),
                      conv.cols, conv.rows, std::move(bytes));
}

static void dispatch_raw(Visualize* v,
                         bag_player::Subscriber& sub,
                         const bag_player::net_message& raw)
{
    v->on_message(raw);

    if (raw.data_type == "sensor_msgs/Image") {
        bag_player::Image m;
        if (sub.decode(raw, m)) {
            v->on_image(QString::fromStdString(m.topic),
                        (int)m.width, (int)m.height,
                        QString::fromStdString(m.encoding));
            push_image_rgba(v, m);
        }
    } else if (raw.data_type == "geometry_msgs/PointStamped") {
        bag_player::PointStamped m;
        if (sub.decode(raw, m))
            v->on_point(QString::fromStdString(m.topic),
                        m.point_x, m.point_y, m.point_z);
    } else if (raw.data_type == "sensor_msgs/PointCloud2") {
#ifdef BAG_PLAYER_HAVE_PCL
        bag_player::PointCloud2 m;
        if (sub.decode(raw, m)) {
            pcl::PointCloud<pcl::PointXYZ> converted;
            const size_t pts = bag_player::to_pcl_cloud(m, converted);
            if (pts > 0) {
                std::vector<float> xyz;
                xyz.reserve(pts * 3);
                for (size_t i = 0; i < pts; ++i) {
                    xyz.push_back(converted.points[i].x);
                    xyz.push_back(converted.points[i].y);
                    xyz.push_back(converted.points[i].z);
                }
                v->on_pointcloud(QString::fromStdString(m.topic), xyz);
            }
        }
#endif
    }
}

// ==========================================================================
// Visualize —— 仿 rviz 主窗口（本类自身即顶层 QMainWindow，见头文件说明）
// ==========================================================================
Visualize::Visualize(QWidget* parent) : QMainWindow(parent)
{
    build_ui();
}

Visualize::~Visualize() = default;

void Visualize::build_ui()
{
    // ---- 左半容器：Remove 按钮条（上） + 信息列表（下）。
    // 该列表最终以 QDockWidget（Displays 面板）停靠在窗体左侧。 ----
    QWidget* left = new QWidget(this);
    QVBoxLayout* left_layout = new QVBoxLayout(left);
    left_layout->setContentsMargins(0, 0, 0, 0);
    left_layout->setSpacing(0);

    // 顶部工具条：Add（弹窗列出全部可用 topic）+ Remove（移除选中订阅）
    QWidget* bar = new QWidget(left);
    QHBoxLayout* bar_layout = new QHBoxLayout(bar);
    bar_layout->setContentsMargins(4, 4, 4, 4);
    bar_layout->setSpacing(4);

    add_btn_ = new QPushButton(QStringLiteral("Add"), bar);
    remove_btn_ = new QPushButton(QStringLiteral("Remove"), bar);
    reset_btn_ = new QPushButton(QStringLiteral("Reset"), bar);
    reset_btn_->setToolTip(QStringLiteral("清除所有订阅的统计与图像显示（变黑图），仅保留订阅配置"));

    bar_layout->addWidget(add_btn_, 0);
    bar_layout->addWidget(remove_btn_, 0);
    bar_layout->addWidget(reset_btn_, 0);
    bar_layout->addStretch(1);

    // Add：弹出子窗口展示发布端当前所有 topic，双击即加入订阅列表
    connect(add_btn_, &QPushButton::clicked, this, &Visualize::show_topic_picker);

    // 移除动作：移除当前选中的订阅行（选中属性子行时向上找到 Display 行）。
    // 灰色提示行/未绑定的行不在 UserRole 数据映射中，自动忽略。
    connect(remove_btn_, &QPushButton::clicked, this, [this]() {
        QTreeWidgetItem* it = nullptr;
        const auto items = tree_->selectedItems();
        if (!items.isEmpty())
            it = items.first();
        else if (QTreeWidgetItem* cur = tree_->currentItem())
            it = cur;
        // 若选中属性子行（无绑定话题），沿父链找到 Display 行
        while (it && it->data(0, Qt::UserRole).isNull())
            it = it->parent();
        if (!it || it->data(0, Qt::UserRole).isNull())
            return;
        const QString topic = it->data(0, Qt::UserRole).toString();
        if (!topic.isEmpty())
            remove_topic(topic);
    });

    // Reset：清除所有订阅的统计信息与图像显示，仅保留订阅配置
    connect(reset_btn_, &QPushButton::clicked, this, &Visualize::reset_stats);

    // 信息列表：每个订阅 = 一个可折叠 Display 行
    // （Name / datatype / 计数 / 信息；Name 可双击重命名，不影响订阅绑定；
    //   展开后话题下拉框横跨整行，用于切换同类型的话题）
    tree_ = new QTreeWidget(left);
    tree_->setColumnCount(4);
    tree_->setHeaderLabels({QStringLiteral("Name"), QStringLiteral("Datatype"),
                            QStringLiteral("Count"), QStringLiteral("Info")});
    tree_->header()->setStretchLastSection(false);
    tree_->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    tree_->header()->setSectionResizeMode(1, QHeaderView::Stretch);
    tree_->header()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    tree_->header()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    // 折叠展开箭头必须显示在顶级 Display 行上（默认即展开可折叠行为）
    tree_->setRootIsDecorated(true);
    tree_->setAlternatingRowColors(true);
    tree_->setMinimumWidth(420);

    // 上部信息列表面板：Add/Remove 工具条 + 订阅树 + 底部状态条
    QWidget* list_panel = new QWidget(left);
    QVBoxLayout* list_layout = new QVBoxLayout(list_panel);
    list_layout->setContentsMargins(0, 0, 0, 0);
    list_layout->setSpacing(0);
    list_layout->addWidget(bar);
    list_layout->addWidget(tree_, 1);

    // 底部单行状态条：连接/扫描/错误等状态反馈每次都覆盖显示，
    // 不往主题列表里塞行，保证列表只含真实订阅话题。
    status_label_ = new QLabel(list_panel);
    status_label_->setFrameStyle(QFrame::StyledPanel | QFrame::Sunken);
    status_label_->setWordWrap(true);
    status_label_->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
    status_label_->setMinimumHeight(30);
    status_label_->setText(QStringLiteral("ready"));
    list_layout->addWidget(status_label_);

    // 左栏信息列表：以 Displays dock 面板形式停靠在窗体左侧（见下方布局代码）
    left_layout->addWidget(list_panel);

    // ---- 右侧（中央）：3D 可视化区域 ----
    view3d_.reset(new ThreeDView(this));
    view3d_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

    // 本类自身即顶层 QMainWindow（嵌套 QMainWindow 作为子控件会导致中央
    // 布局失效/界面白板）。布局（仿 rviz Displays 面板）：
    //   central = 3D 视图；左侧停靠"Displays"信息列表面板；
    //   图像面板默认叠加停靠在 Displays 下方（左下角，见 ensure_image_view），
    //   并可随时拖动到上/下/左/右边缘嵌入或脱出为独立浮动窗。
    setDockNestingEnabled(true);   // 允许面板在边缘再次嵌套停靠
    setCentralWidget(view3d_.get());

    // 信息列表包成左侧 Displays dock 面板
    displays_dock_ = new QDockWidget(QStringLiteral("Displays"), this);
    displays_dock_->setObjectName(QStringLiteral("displays_dock"));
    displays_dock_->setWidget(list_panel);
    displays_dock_->setFeatures(QDockWidget::DockWidgetMovable |
                                QDockWidget::DockWidgetFloatable);
    displays_dock_->resize(460, 640);
    addDockWidget(Qt::LeftDockWidgetArea, displays_dock_);

    // 主线程定时泵送：后台线程写入的缓冲在每个 tick 刷到 UI
    QTimer* timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this]() { flush(); });
    timer->start(50);

    // 图像窗口 resize 防抖：拖动停止一段时间后对所有窗口做一次平滑重绘
    image_smooth_timer_ = new QTimer(this);
    image_smooth_timer_->setSingleShot(true);
    image_smooth_timer_->setInterval(250);
    connect(image_smooth_timer_, &QTimer::timeout, this, [this]() {
        for (auto& kv : image_views_)
            paint_image(kv.second, true);
    });
}

// ==========================================================================
// Add 按钮：弹出子窗口列出发布端当前所有可用 topic。
// 枚举在后台线程进行（复用 Subscriber 空订阅握手 + 立即断开），
// 结果通过 qApp 排队回到主线程再弹对话框，保证事件循环不被阻塞。
// 扫描期间 Add 按钮置灰并改为 "Scanning…"，反馈不写进主题列表；
// 再次点击 Add 即重新扫描（每次扫描都是全新结果，不会累积旧行）。
// ==========================================================================
void Visualize::show_topic_picker()
{
    add_btn_->setEnabled(false);
    add_btn_->setText(QStringLiteral("Scanning…"));

    std::thread([]() {
        std::vector<std::pair<std::string, std::string>> topics;
        const bool ok = bag_player::Subscriber::list_all_topics(topics, 2.0);
        QMetaObject::invokeMethod(qApp, [ok, topics = std::move(topics)]() {
            Visualize* v = g_vis.load(std::memory_order_relaxed);
            if (!v)
                return;   // 窗口已关闭
            v->add_btn_->setEnabled(true);
            v->add_btn_->setText(QStringLiteral("Add"));
            if (!ok || topics.empty()) {
                v->notify(QStringLiteral("no topics available (publisher offline?)"));
                return;
            }
            {
                // 保存扫描结果：供各 Display 行的"同类型切换"下拉框使用
                std::lock_guard<std::mutex> lk(v->mtx_);
                v->available_topics_.clear();
                for (const auto& kv : topics)
                    v->available_topics_[kv.first] = kv.second;
            }
            v->refresh_combos();   // 同步更新各行的下拉列表

            // 已订阅的话题在弹窗中置灰，避免重复添加
            std::set<std::string> taken;
            {
                std::lock_guard<std::mutex> lk(v->mtx_);
                for (const auto& kv : v->rows_)
                    taken.insert(kv.first);
            }
            TopicPickerDialog dlg(topics, taken, v);
            dlg.exec();
        }, Qt::QueuedConnection);
    }).detach();
}

// ==========================================================================
// 动态订阅：把 (topic) 加入列表，并在后台线程订阅该话题。
// 话题由启动命令行指定；消息类型在数据到达时自动识别，无需预选。
// ==========================================================================
void Visualize::add_topic(const QString& topic)
{
    const std::string t = topic.toStdString();
    bool duplicate = false;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        duplicate = (rows_.count(t) != 0);
        if (!duplicate) {
            // 先占位登记，使随后到达的回调能找到行；
            // 行做成 rviz 风格可折叠 Display（名称默认取 datatype 后缀）。
            RowInfo r;
            std::string dt;
            const auto ait = available_topics_.find(t);
            if (ait != available_topics_.end())
                dt = ait->second;
            r.item = make_display_item(topic, dt);
            rows_[t] = r;
        }
    }
    if (duplicate) {
        // 已订阅：弹窗中该行已置灰，正常情况下到不了这里，直接忽略
        return;
    }
    // 添加弹窗类型已知的 Image 话题：立即创建图像窗口（数据未到达时占位）
    const auto ait2 = available_topics_.find(t);
    if (ait2 != available_topics_.end() && ait2->second == "sensor_msgs/Image")
        ensure_image_view(topic);
    launch_subscribe(topic);
}

// datatype 的后缀名：取最后一个 '/' 之后的部分（sensor_msgs/Image -> Image）；
// 无 '/' 时用整个 datatype；为空则返回空串。用于 Display 的默认名称。
static QString data_type_suffix(const std::string& dt)
{
    if (dt.empty())
        return QString();
    const std::size_t pos = dt.find_last_of('/');
    if (pos == std::string::npos)
        return QString::fromStdString(dt);
    return QString::fromStdString(dt.substr(pos + 1));
}

// ==========================================================================
// rviz 风格 Display 行构造：行本身可折叠，第 0 列显示 Display 名称——默认取
// datatype 的后缀名（如 Image / Imu / PointCloud2）；data_type 未知（如命令行
// 启动、首条消息未到）时先用话题名占位，待 flush 识别类型后自动改后缀名；
// 一旦用户双击手动改名，就不再自动覆盖。第 1 列显示 datatype。
// 绑定的话题存于第 0 列 Qt::UserRole 数据中（与显示名称解耦），
// Qt::UserRole+1 存"最后自动生成的名称"，用于判断用户是否手动改过名。
// 展开后是话题选择子行（label 列留空），QComboBox 横跨整行：
// 下拉列出同类型的所有可用 topic（来自最近一次扫描结果 available_topics_），
// 选中即把本 Display 切换到另一个话题。
// ==========================================================================
QTreeWidgetItem* Visualize::make_display_item(const QString& topic,
                                              const std::string& data_type)
{
    QString auto_name = topic;   // 类型未知时先用话题名占位
    if (!data_type.empty()) {
        const QString suffix = data_type_suffix(data_type);
        if (!suffix.isEmpty())
            auto_name = suffix;
    }

    QTreeWidgetItem* it = new QTreeWidgetItem(tree_);
    it->setText(0, auto_name);   // 默认名称 = datatype 后缀；双击可改
    it->setData(0, Qt::UserRole, topic);       // 绑定的订阅话题（不随名称变）
    it->setData(0, Qt::UserRole + 1, auto_name);   // 最后自动生成的名称
    it->setFlags(it->flags() | Qt::ItemIsEditable);
    it->setText(1, QStringLiteral("..."));
    it->setText(2, QStringLiteral("0"));

    // 话题选择子行：无标签文本，下拉框横跨整行
    QTreeWidgetItem* prop = new QTreeWidgetItem(it);
    prop->setFlags(prop->flags() & ~Qt::ItemIsEditable);
    prop->setFirstColumnSpanned(true);
    QComboBox* cb = new QComboBox(tree_);
    cb->addItem(topic);
    tree_->setItemWidget(prop, 0, cb);
    connect(cb, &QComboBox::activated, this, [this, it, cb](int index) {
        const QString t = cb->itemText(index);
        if (!t.isEmpty() && t != it->data(0, Qt::UserRole).toString())
            switch_topic(it, t);
    });
    return it;
}

QComboBox* Visualize::combo_of(QTreeWidgetItem* item) const
{
    if (!item)
        return nullptr;
    for (int i = 0; i < item->childCount(); ++i) {
        QTreeWidgetItem* ch = item->child(i);
        QWidget* w = tree_->itemWidget(ch, 0);
        if (QComboBox* cb = qobject_cast<QComboBox*>(w))
            return cb;
    }
    return nullptr;
}

// 按类型填充下拉框：available_topics_ 里与该类型相同的 topic 全部列出；
// 无扫描结果时仅保留当前话题。当前 topic 始终处于选中态。
void Visualize::populate_combo(QTreeWidgetItem* item, const std::string& type)
{
    QComboBox* cb = combo_of(item);
    if (!cb)
        return;
    const QString cur = item ? item->data(0, Qt::UserRole).toString() : QString();
    cb->blockSignals(true);
    cb->clear();
    {
        std::lock_guard<std::mutex> lk(mtx_);
        for (const auto& kv : available_topics_)
            if (kv.second == type)
                cb->addItem(QString::fromStdString(kv.first));
    }
    // 保证下拉框显示与行标题一致（扫描列表缺当前项时也补上）
    if (cb->count() == 0 || cb->findText(cur) < 0)
        cb->addItem(cur);
    cb->setCurrentIndex(cb->findText(cur));
    cb->blockSignals(false);
}

// 扫描结果更新后，刷新所有"类型已知"的 Display 行下拉框。
void Visualize::refresh_combos()
{
    std::vector<std::pair<QTreeWidgetItem*, std::string>> list;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        for (const auto& kv : rows_)
            if (!kv.second.data_type.empty())
                list.emplace_back(kv.second.item, kv.second.data_type);
    }
    for (const auto& e : list)
        populate_combo(e.first, e.second);
}

// ==========================================================================
// 切换 Display 的话题：释放旧订阅、Display 行沿用同一 item（显示名称不变，
// 仅更新绑定的话题）、后台订阅新话题。
// 下拉框里只可能有同类型的名称，因此类型信息在首条消息到达后重新识别。
// 若目标话题已在列表存在，则整行删除（避免同话题重复订阅）。
// ==========================================================================
void Visualize::switch_topic(QTreeWidgetItem* item, const QString& new_topic)
{
    if (!item || new_topic == item->data(0, Qt::UserRole).toString())
        return;
    const QString old_topic = item->data(0, Qt::UserRole).toString();
    const std::string old_s = old_topic.toStdString();
    const std::string new_s = new_topic.toStdString();

    // 1) 释放旧订阅（所有路径都需要）
    std::shared_ptr<Subscription> keep;
    for (auto it = subs_.begin(); it != subs_.end(); ++it) {
        if ((*it)->topic == old_s) {
            keep = std::move(*it);
            subs_.erase(it);
            break;
        }
    }
    if (keep)
        keep->sub.disconnect();

    // 2) 数据行换 key；目标话题已存在时删除本行
    bool drop = false;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        drop = (rows_.count(new_s) != 0);
        auto it = rows_.find(old_s);
        if (it != rows_.end()) {
            RowInfo r = it->second;
            r.count = 0;
            r.data_type.clear();
            r.last_info.clear();
            rows_.erase(it);
            if (!drop)
                rows_[new_s] = r;
        }
        if (drop)
            delete item;   // 旧订阅已释放，行无用途
    }
    if (drop) {
        close_image_view(old_topic);   // 目标话题另有行：本行图像窗口关闭
        return;
    }

    // 3) 更新绑定的订阅话题（显示名称不变），计数/类型复位后后台订阅新话题
    item->setData(0, Qt::UserRole, new_topic);
    item->setText(1, QStringLiteral("..."));
    item->setText(2, QStringLiteral("0"));
    item->setText(3, QString());
    if (QComboBox* cb = combo_of(item)) {
        cb->blockSignals(true);
        cb->setCurrentText(new_topic);   // 新话题若在同类型列表中已存在则选中它
        cb->blockSignals(false);
    }
    retarget_image_view(old_topic, new_topic);   // 图像窗口重绑到新话题
    launch_subscribe(new_topic);
}

// ==========================================================================
// 后台订阅公共部分：add_topic / switch_topic 复用。
// subscribe() 在发布端未启动时会阻塞等待连接，必须移到后台线程。
// 回调捕获 this / Subscriber 引用：Subscriber 析构会 wait() 汇合后台线程，
// 回调执行期间必然存活，因此用引用即可（避免 shared_ptr 循环引用）。
// ==========================================================================
void Visualize::launch_subscribe(const QString& topic)
{
    const std::string t = topic.toStdString();
    auto sub = std::make_shared<Subscription>();
    sub->topic = t;

    std::thread([this, sub, t]() {
        bag_player::Subscriber& S = sub->sub;
        // 原始回调接口：先拿 net_message，按 data_type 自动识别类型再解码
        const bool ok = S.subscribe(
            t,
            [this, &S](const bag_player::net_message& raw) -> bool {
                Visualize* v = g_vis.load(std::memory_order_relaxed);
                if (!v)
                    return false;   // 窗口已关闭：停止回调
                dispatch_raw(v, S, raw);
                return true;
            });

        // 回主线程更新状态：以 qApp 为接收人可避免窗口已关闭时悬垂。
        const QString msg = ok
            ? QStringLiteral("subscribed: %1").arg(QString::fromStdString(t))
            : QStringLiteral("subscribe failed: %1 (publisher offline?)")
                  .arg(QString::fromStdString(t));
        QMetaObject::invokeMethod(qApp, [msg]() {
            Visualize* v = g_vis.load(std::memory_order_relaxed);
            if (v)
                v->notify(msg);
        }, Qt::QueuedConnection);
    }).detach();

    // 后台线程持有 shared_ptr 副本，因此本句之后即便立即 Remove
    // 也不会在订阅过程中释放 Subscriber。
    subs_.push_back(std::move(sub));
}

void Visualize::remove_topic(const QString& topic)
{
    const std::string t = topic.toStdString();

    // 先确认是真实订阅行（灰色状态提示等不在此列），避免无谓操作
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (rows_.count(t) == 0)
            return;
    }

    // 断开并释放订阅（先在本地保留引用，避免断开瞬间析构 Subscriber）
    std::shared_ptr<Subscription> keep;
    for (auto it = subs_.begin(); it != subs_.end(); ++it) {
        if ((*it)->topic == t) {
            keep = std::move(*it);
            subs_.erase(it);
            break;
        }
    }
    if (keep)
        keep->sub.disconnect();

    // 从列表与数据行移除（Qt 对象删除放到锁外）
    QTreeWidgetItem* victim = nullptr;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        auto it = rows_.find(t);
        if (it != rows_.end()) {
            victim = it->second.item;   // 删除 QTreeWidgetItem 即从树中移除
            rows_.erase(it);
        }
        image_pending_.erase(t);   // 残留帧缓冲一并清掉
    }
    if (victim)
        delete victim;

    // 若是图像话题，其图像窗口一并关闭（窗口内嵌 close_image_view，幂等）
    close_image_view(topic);
}

// ==========================================================================
// Reset：清除所有订阅的统计信息与图像显示（图像窗口变为黑图），
// 仅保留订阅配置——Display 行、话题绑定、下拉框、图像窗口结构都原样保留。
// 之后新数据到达仍会继续正常计数与显示。
// ==========================================================================
void Visualize::reset_stats()
{
    // 1) 数据缓冲复位（后台线程同时仍在写，需要加锁），并弃用已缓冲的图像帧
    std::vector<QTreeWidgetItem*> items;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        for (auto& kv : rows_) {
            kv.second.count = 0;
            kv.second.last_info.clear();
            items.push_back(kv.second.item);
        }
        for (auto& kv : image_pending_)
            kv.second.valid = false;   // 已缓冲帧作废，防止下一次 flush 再刷出来
    }
    // 2) 信息列表行复位（计数归 0、Info 清空）
    for (QTreeWidgetItem* it : items)
        if (it) {
            it->setText(2, QStringLiteral("0"));
            it->setText(3, QString());
        }
    // 3) 图像窗口清成黑图：只清画面，保留窗口（标题栏/关闭按钮/订阅绑定）
    for (auto& kv : image_views_) {
        if (kv.second.image_label) {
            kv.second.last_frame = QImage();   // 清掉最近帧，防止平滑重绘时复用
            kv.second.image_label->clear();
            kv.second.image_label->setText(QStringLiteral("cleared"));
        }
    }
    notify(QStringLiteral("统计信息已清除"));
}

// ==========================================================================
// 图像窗口：订阅 sensor_msgs/Image 话题时创建；窗口左上角有关闭按钮，
// 点击即关闭窗口并移除对应订阅。所有图像 UI 仅主线程访问。
// ==========================================================================
void Visualize::on_image_frame(const QString& topic, int width, int height,
                               std::vector<char> rgba8)
{
    std::lock_guard<std::mutex> lk(mtx_);
    ImageFrame& f = image_pending_[topic.toStdString()];
    f.width = width;
    f.height = height;
    f.rgba = std::move(rgba8);
    f.valid = true;
}

void Visualize::ensure_image_view(const QString& topic)
{
    const std::string t = topic.toStdString();
    if (image_views_.count(t))
        return;

    ImageView v;
    v.topic = topic;

    // 图像窗口：标题栏（话题名 + 左上角"✕"关闭按钮）+ 帧显示区。
    // 整个 panel 装入 QDockWidget，可拖动停靠或浮动（仿 rviz）。
    QWidget* panel = new QWidget;
    panel->setProperty("image_topic", QVariant(topic));
    QVBoxLayout* p = new QVBoxLayout(panel);
    p->setContentsMargins(2, 2, 2, 2);
    p->setSpacing(2);

    QWidget* hdr = new QWidget(panel);
    QHBoxLayout* h = new QHBoxLayout(hdr);
    h->setContentsMargins(4, 2, 4, 2);
    QLabel* name = new QLabel(topic, hdr);
    name->setTextInteractionFlags(Qt::TextSelectableByMouse);
    QPushButton* close_btn = new QPushButton(QStringLiteral("✕"), hdr);
    close_btn->setToolTip(QStringLiteral("关闭图像窗口并移除该订阅"));
    close_btn->setFixedSize(22, 22);
    h->addWidget(name);
    h->addStretch(1);
    h->addWidget(close_btn);
    p->addWidget(hdr);

    QLabel* img = new QLabel(panel);
    img->setAlignment(Qt::AlignCenter);
    img->setMinimumSize(210, 130);
    img->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    img->setStyleSheet(QStringLiteral(
        "background-color:#202020; color:#777; border:1px solid #444;"));
    img->setText(QStringLiteral("waiting for image..."));
    p->addWidget(img, 1);

    v.panel = panel;
    v.image_label = img;
    image_views_[t] = v;

    // 创建浮动/可停靠面板：允许拖到四边嵌入或脱出浮动（保留自绘"✕"关订阅）
    QDockWidget* dock = new QDockWidget(topic, this);
    dock->setObjectName(QStringLiteral("img_") + topic);
    dock->setWidget(panel);
    dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea |
                          Qt::TopDockWidgetArea | Qt::BottomDockWidgetArea);
    dock->setFeatures(QDockWidget::DockWidgetMovable |
                      QDockWidget::DockWidgetFloatable);
    dock->resize(420, 320);
    v.dock = dock;

    // 默认布局（仿 rviz）：左侧 Displays 信息列表，其下方（同列，左下角）
    // 叠加停靠图像面板，不占用中央 3D 视图。第一个图像与 Displays 垂直分栏
    // 并列；第二个再与第一个垂直分栏（两图同屏、可调占比）；第三个起与
    // 最近一个合为标签页。任一面板都可拖动到上/下/左/右或脱出浮动。
    if (!displays_dock_)
        return;
    if (!last_image_dock_) {
        addDockWidget(Qt::LeftDockWidgetArea, dock);
        splitDockWidget(displays_dock_, dock, Qt::Vertical);
    } else if ((int)image_views_.size() <= 2) {
        splitDockWidget(last_image_dock_, dock, Qt::Vertical);
    } else {
        tabifyDockWidget(last_image_dock_, dock);
    }
    last_image_dock_ = dock;

    // 更新 map，挂接关窗动作与 resize 防抖
    image_views_[t] = v;
    connect(close_btn, &QPushButton::clicked, this,
            [this, topic]() { close_image_view(topic); });
    panel->installEventFilter(this);
}

void Visualize::close_image_view(const QString& topic)
{
    const std::string t = topic.toStdString();
    auto it = image_views_.find(t);
    if (it != image_views_.end()) {
        if (last_image_dock_ == it->second.dock)
            last_image_dock_ = nullptr;
        // 删除 dock 会连带删除其内部的 panel（QDockWidget 拥有其 widget）
        delete it->second.dock;
        image_views_.erase(it);
    }
    // 无论关闭按钮触发还是 Remove 按钮触发，都移除对应订阅（幂等）
    remove_topic(topic);
}

void Visualize::retarget_image_view(const QString& old_topic,
                                    const QString& new_topic)
{
    const std::string o = old_topic.toStdString();
    const std::string n = new_topic.toStdString();
    auto it = image_views_.find(o);
    if (it == image_views_.end())
        return;
    ImageView v = std::move(it->second);
    image_views_.erase(it);
    if (image_views_.count(n)) {
        // 目标话题已有自己的图像窗口：本行窗口关闭（目标窗口保留）
        if (last_image_dock_ == v.dock)
            last_image_dock_ = nullptr;
        if (v.dock)
            v.dock->deleteLater();
        return;
    }
    v.topic = new_topic;
    if (v.panel)
        v.panel->setProperty("image_topic", QVariant(new_topic));
    if (v.dock)
        v.dock->setWindowTitle(new_topic);   // 面板标题同步显示新话题
    image_views_[n] = std::move(v);
}

void Visualize::paint_image(ImageView& view, bool smooth)
{
    if (!view.image_label || view.last_frame.isNull())
        return;
    const QSize area = view.image_label->size();
    if (area.width() < 4 || area.height() < 4)
        return;
    QPixmap pm = QPixmap::fromImage(view.last_frame);
    if (pm.size() != area)
        pm = pm.scaled(area, Qt::KeepAspectRatio,
                       smooth ? Qt::SmoothTransformation
                              : Qt::FastTransformation);
    view.image_label->setPixmap(pm);
}

bool Visualize::eventFilter(QObject* obj, QEvent* ev)
{
    if (ev->type() == QEvent::Resize && obj) {
        // 拖动分隔条 / 拉伸窗口会高频触发 Resize：
        // 1) 立即用快速缩放（FastTransformation，开销远小于平滑）重绘该窗口，
        //    保证拖动过程实时跟手；
        // 2) 启动防抖延迟，停顿 250ms 后对所有窗口做一次平滑精修。
        const QString t = obj ? obj->property("image_topic").toString() : QString();
        if (!t.isEmpty()) {
            auto it = image_views_.find(t.toStdString());
            if (it != image_views_.end())
                paint_image(it->second, false);
        }
        if (image_smooth_timer_)
            image_smooth_timer_->start();
    }
    return QMainWindow::eventFilter(obj, ev);
}

void Visualize::on_message(const bag_player::net_message& msg)
{
    // 后台线程调用：只写缓冲，不做任何 Qt 操作
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = rows_.find(msg.topic);
    if (it != rows_.end()) {
        ++it->second.count;
        if (it->second.data_type.empty())   // 首条消息到达，自动识别类型
            it->second.data_type = msg.data_type;
    }
}

void Visualize::on_image(const QString& topic, int width, int height,
                         const QString& encoding)
{
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = rows_.find(topic.toStdString());
    if (it != rows_.end()) {
        it->second.last_info = "image " + std::to_string(width) + "x" +
                               std::to_string(height) + " " +
                               encoding.toStdString();
    }
}

void Visualize::on_point(const QString& topic, double x, double y, double z)
{
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = rows_.find(topic.toStdString());
    if (it != rows_.end()) {
        it->second.last_info = "point (" + std::to_string(x) + ", " +
                               std::to_string(y) + ", " + std::to_string(z) + ")";
    }
}

void Visualize::on_pointcloud(const QString& topic, const std::vector<float>& xyz,
                              size_t max_points)
{
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = rows_.find(topic.toStdString());
    if (it == rows_.end())
        return;   // 话题已移除：残留回调不再改写 3D 缓冲

    const size_t take = std::min(xyz.size(), max_points * 3);
    cloud_pending_.assign(xyz.begin(), xyz.begin() + (ptrdiff_t)take);
    cloud_dirty_ = true;
    it->second.last_info = "points " + std::to_string(take / 3);
}

void Visualize::notify(const QString& text)
{
    // 底部状态条单行覆盖显示（仅主线程调用），不往主题列表里塞行
    if (status_label_)
        status_label_->setText(text);
}

QString Visualize::status_format_count(long n) const
{
    return QString::number(n);
}

void Visualize::refresh3D()
{
    if (view3d_)
        view3d_->refresh();
}

void Visualize::flush()
{
    // 快照缓冲，避免持锁做 Qt/VTK 操作
    struct RowSnap {
        QString topic;              // 绑定话题（类型识别后据此建图像窗口）
        QTreeWidgetItem* item;      // 主线程持有，锁内取值后游离使用不再访问 rows_
        long count;
        std::string data_type;
        std::string info;
    };
    std::vector<RowSnap> snap;
    std::vector<std::pair<std::string, ImageFrame>> frames;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        snap.reserve(rows_.size());
        for (const auto& kv : rows_)
            snap.push_back({QString::fromStdString(kv.first), kv.second.item,
                            kv.second.count, kv.second.data_type,
                            kv.second.last_info});
        for (auto& kv : image_pending_)
            if (kv.second.valid) {
                frames.emplace_back(kv.first, kv.second);
                kv.second.valid = false;   // 只取最新一帧，旧帧丢弃
            }
        if (cloud_dirty_) {
            cloud_snap_.swap(cloud_pending_);
            cloud_pending_.clear();
            cloud_dirty_ = false;
        }
    }

    // 更新信息列表（item 指针仅主线程使用，无需加锁）
    for (const auto& r : snap) {
        if (!r.item)
            continue;
        if (!r.data_type.empty()) {
            const QString dt = QString::fromStdString(r.data_type);
            if (r.item->text(1) != dt) {
                r.item->setText(1, dt);
                // 类型首条消息刚识别出来：把下拉框填充为该类型的所有可选 topic
                populate_combo(r.item, r.data_type);
                // 若用户尚未手动改名，把 Name 自动更新为 datatype 后缀
                const QString lastAuto = r.item->data(0, Qt::UserRole + 1).toString();
                if (lastAuto.isEmpty() || r.item->text(0) == lastAuto) {
                    const QString suffix = data_type_suffix(r.data_type);
                    if (!suffix.isEmpty()) {
                        r.item->setText(0, suffix);
                        r.item->setData(0, Qt::UserRole + 1, suffix);
                    }
                }
            }
        }
        r.item->setText(2, status_format_count(r.count));
        r.item->setText(3, QString::fromStdString(r.info));
        // 识别为 Image 话题后确保有图像窗口（幂等；Add 添加时类型已知会提前创建）
        if (r.data_type == "sensor_msgs/Image")
            ensure_image_view(r.topic);
    }

    // 把最新图像帧显示到对应图像窗口
    for (auto& kv : frames) {
        auto vit = image_views_.find(kv.first);
        if (vit == image_views_.end())
            continue;
        const ImageFrame& f = kv.second;
        if (f.width <= 0 || f.height <= 0 ||
            (size_t)f.width * (size_t)f.height * 4 != f.rgba.size())
            continue;
        QImage img((const uchar*)f.rgba.data(), f.width, f.height,
                   4 * f.width, QImage::Format_RGBA8888);
        vit->second.last_frame = img.copy();   // 深度拷贝，脱离跨线程缓冲
        paint_image(vit->second);
    }

    // 更新 3D 视图
    if (view3d_)
        view3d_->set_cloud(cloud_snap_);
}

// ==========================================================================
// 顶层 main：命令行位置参数即要订阅的话题（与发布端同样是无前缀单词）。
// 不预设任何默认订阅；消息类型由数据自动识别。
//   rviz /imu0 /cam1/image_raw /velodyne_points   rviz help
// ==========================================================================
static void print_usage(const char* prog)
{
    fprintf(stderr,
            "Usage: %s [topic ...]\n"
            "       %s help\n"
            "Visualizer: an rviz-like window. Each command-line argument is a\n"
            "topic to subscribe (message type is auto-detected at runtime).\n"
            "No default topics; use the Add button to pick more from the list of\n"
            "Topics (plain words, no dashes):\n"
            "  /imu0 /cam1/image_raw /velodyne_points ...   topics to display\n",
            prog, prog);
}

int main(int argc, char** argv)
{
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
    // QVTK 要求 QSurfaceFormat 默认格式在 QApplication 创建前设置
    QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
#endif
    QApplication app(argc, argv);

    // 收集作为话题的 CLI 位置参数（纯词，无前缀；help 或 '-' 开头均打印帮助）
    std::vector<QString> requested;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "help" || (!a.empty() && a[0] == '-')) {
            print_usage(argv[0]);
            return EXIT_SUCCESS;
        }
        requested.push_back(QString::fromLocal8Bit(argv[i]));
    }

    Visualize vis;
    g_vis.store(&vis, std::memory_order_relaxed);
    vis.setWindowTitle(QStringLiteral("bag_reader rviz"));
    vis.resize(1280, 800);
    vis.show();

    // 订阅命令行指定的话题（无预设默认）
    for (const QString& topic : requested)
        vis.add_topic(topic);

    const int ret = app.exec();
    g_vis.store(nullptr, std::memory_order_relaxed);
    return ret;
}