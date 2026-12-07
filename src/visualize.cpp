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
#include <QColorDialog>
#include <QComboBox>
#include <QContextMenuEvent>
#include <QDialog>
#include <QDockWidget>
#include <QDrag>
#include <QDragEnterEvent>
#include <QDragMoveEvent>
#include <QDropEvent>
#include <QMimeData>
#include <QEvent>
#include <QFontMetrics>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QImage>
#include <QLabel>
#include <QListWidget>
#include <QMainWindow>
#include <QPainter>
#include <QPainterPath>
#include <QAction>
#include <QActionGroup>
#include <QMenu>
#include <QMenuBar>
#include <QMetaObject>
#include <QMouseEvent>
#include <QNativeGestureEvent>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QSurfaceFormat>
#include <QVector2D>
#include <QVector4D>
#include <QPixmap>
#include <QPolygonF>
#include <QWheelEvent>
#include <QPushButton>
#include <QSettings>
#include <QStringList>
#include <QSizePolicy>
#include <QSpinBox>
#include <QStandardPaths>
#include <QSplitter>
#include <QTabWidget>
#include <QTimer>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <deque>
#include <functional>
#include <limits>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef BAG_PLAYER_HAVE_VTK_VIZ
#include <QSurfaceFormat>
#include <QVTKOpenGLNativeWidget.h>
#include <vtkActor.h>
#include <vtkAxesActor.h>
#include <vtkUnsignedCharArray.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkPlaneSource.h>
#include <vtkPointData.h>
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
        // 与 rviz 同技术栈：QVTKOpenGLNativeWidget + vtkRenderer。
        // 子控件必须随父面板拉伸铺满；没有布局的话 VTK 窗口只会按默认
        // sizeHint 缩在左上角一小块（这是此前 3D 显示偏小的根因）。
        view_ = new QVTKOpenGLNativeWidget(this);
        view_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        view_->installEventFilter(this);   // 交互门禁，见 eventFilter()
        renderer_->SetBackground(0.10, 0.10, 0.11);
        win_->AddRenderer(renderer_);
        view_->setRenderWindow(win_);

        // 点云几何组按话题动态创建：每个 PointCloud2 话题一张独立
        // poly/mapper/actor（见 set_clouds），支持多话题叠加渲染。

        // 地面网格（仿 rviz Grid 显示）：单位 1m，位于 xy 平面（z=0 水平面）
        const double half_span = 20.0;             // 半边 20m -> 40 x 40 m 网格
        grid_plane_->SetOrigin(-half_span, -half_span, 0.0);
        grid_plane_->SetPoint1(half_span, -half_span, 0.0);
        grid_plane_->SetPoint2(-half_span, half_span, 0.0);
        grid_plane_->SetXResolution((int)(2.0 * half_span));   // 每条 1m
        grid_plane_->SetYResolution((int)(2.0 * half_span));
        grid_mapper_->SetInputConnection(grid_plane_->GetOutputPort());
        grid_actor_->SetMapper(grid_mapper_);
        grid_actor_->GetProperty()->SetColor(0.55, 0.55, 0.55);
        grid_actor_->GetProperty()->SetRepresentationToWireframe();
        grid_actor_->GetProperty()->SetLineWidth(1.0);
        renderer_->AddActor(grid_actor_);

        // 坐标轴（仿 rviz 的 Axes 显示）：仅保留中心三色坐标线，
        // 隐藏 X / Y / Z 大号文字标签
        axes_->SetTotalLength(5.0, 5.0, 5.0);
        axes_->SetCylinderRadius(0.02);
        axes_->SetAxisLabels(false);
        renderer_->AddActor(axes_);

        // 初始空场景相机动效：等首个点云到来后再 ResetCamera
        renderer_->ResetCamera();
#endif

        // 无 VTK 时退化为占位面板
        placeholder_ = new QLabel(this);
        placeholder_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        placeholder_->setAlignment(Qt::AlignCenter);
        placeholder_->setText(QStringLiteral("3D view\n(VTK not built)"));
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
        placeholder_->hide();
#endif

        // 统一布局：VTK 视口（或占位标签）填满整个面板
        auto* lay = new QVBoxLayout(this);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->setSpacing(0);
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
        lay->addWidget(view_);
#endif
        lay->addWidget(placeholder_);
    }

    // 每个 PointCloud2 话题的渲染帧（flush 组装：数据 + 该话题行的最新设置）
    struct CloudFrame {
        std::string topic;
        std::vector<float> xyz;         // 交错 x,y,z
        std::vector<float> intensity;   // 同序强度（无字段为 NaN 占位）
        std::vector<uint32_t> rgba;     // 同序打包颜色（无字段为 0）
        std::string transformer;        // FlatColor / AxisColor / Intensity / RGB8
        int size_pixels = 2;            // Size (Pixels)
        double size_m = 0.0;            // Size (m)，>0 优先
        float color_r = 0.85f, color_g = 0.62f, color_b = 0.20f;  // FlatColor 纯色
    };

    // 多话题叠加渲染（主线程调用）：每个 PointCloud2 话题一张独立
    // poly/mapper/actor，同时可见互不覆盖；这正是双话题不"来回闪烁"
    // 的关键——此前所有话题共用一份全局缓冲，消息交替到达时互相覆盖。
    // alive_topics：当前仍订阅的点云话题集合；不在其中的几何组已移除
    // 或切换走，其 actor 从场景删除，避免残留幽灵点云。
    void set_clouds(std::vector<CloudFrame> frames,
                    const std::vector<std::string>& alive_topics)
    {
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
        std::set<std::string> alive(alive_topics.begin(), alive_topics.end());
        for (auto it = geoms_.begin(); it != geoms_.end();) {
            if (!alive.count(it->first)) {
                CloudGeom* g = it->second.get();
                if (g && g->in_scene)
                    renderer_->RemoveActor(g->actor);
                it = geoms_.erase(it);
            } else {
                ++it;
            }
        }

        // 逐帧更新对应话题的几何组
        for (const auto& f : frames) {
            auto p = geoms_.try_emplace(f.topic).first;
            if (!p->second)
                p->second = std::make_unique<CloudGeom>();
            CloudGeom& g = *p->second;
            const vtkIdType n = (vtkIdType)(f.xyz.size() / 3);

            g.points->SetNumberOfPoints(n);
            for (vtkIdType i = 0; i < n; ++i)
                g.points->InsertPoint(i, f.xyz[3 * i], f.xyz[3 * i + 1],
                                      f.xyz[3 * i + 2]);
            g.cells->Reset();
            g.cells->InsertNextCell(n);
            for (vtkIdType i = 0; i < n; ++i)
                g.cells->InsertCellPoint(i);

            // ---- 按 Color Transformer 生成逐点 RGB（数据缺失时走纯色回退）----
            bool colored = false;
            std::vector<unsigned char> rgb;
            if (f.transformer == "Intensity" && f.intensity.size() >= (size_t)n) {
                // 强度灰度：归一化到 [0,255]，NaN 点落在最小值端
                float lo = std::numeric_limits<float>::max();
                float hi = -lo;
                for (size_t i = 0; i < (size_t)n; ++i) {
                    const float v = f.intensity[i];
                    if (std::isfinite(v)) {
                        lo = std::min(lo, v);
                        hi = std::max(hi, v);
                    }
                }
                if (std::isfinite(lo) && lo < hi) {
                    rgb.resize((size_t)n * 3);
                    for (size_t i = 0; i < (size_t)n; ++i) {
                        const float t = (f.intensity[i] - lo) / (hi - lo);
                        const unsigned char gc = (unsigned char)(255.0f * t);
                        rgb[3 * i] = gc; rgb[3 * i + 1] = gc; rgb[3 * i + 2] = gc;
                    }
                    colored = true;
                }
            } else if (f.transformer == "RGB8" && f.rgba.size() >= (size_t)n) {
                // 点云自带颜色：UINT32 打包 0x00RRGGBB（r/g/b 与 alpha 对齐）
                rgb.resize((size_t)n * 3);
                for (size_t i = 0; i < (size_t)n; ++i) {
                    rgb[3 * i]     = (unsigned char)((f.rgba[i] >> 16) & 0xFF); // R
                    rgb[3 * i + 1] = (unsigned char)((f.rgba[i] >>  8) & 0xFF); // G
                    rgb[3 * i + 2] = (unsigned char)((f.rgba[i]      ) & 0xFF); // B
                }
                colored = true;
            } else if (f.transformer == "AxisColor") {
                // 坐标轴方向着色：分量 = 该坐标绝对值占点云最大绝对坐标的比例
                float m = 0.0f;
                for (size_t i = 0; i < (size_t)n; ++i) {
                    m = std::max(m, std::fabs(f.xyz[3 * i]));
                    m = std::max(m, std::fabs(f.xyz[3 * i + 1]));
                    m = std::max(m, std::fabs(f.xyz[3 * i + 2]));
                }
                if (m > 0.0f) {
                    rgb.resize((size_t)n * 3);
                    for (size_t i = 0; i < (size_t)n; ++i) {
                        rgb[3 * i]     = (unsigned char)(255.0f * std::fabs(f.xyz[3 * i]) / m);
                        rgb[3 * i + 1] = (unsigned char)(255.0f * std::fabs(f.xyz[3 * i + 1]) / m);
                        rgb[3 * i + 2] = (unsigned char)(255.0f * std::fabs(f.xyz[3 * i + 2]) / m);
                    }
                    colored = true;
                }
            }
            // FlatColor / 数据缺失回退：单一纯色，不启用逐点标量
            if (colored && n > 0) {
                g.colors->SetNumberOfComponents(3);
                g.colors->SetNumberOfTuples(n);
                std::memcpy(g.colors->GetVoidPointer(0), rgb.data(), rgb.size());
                g.poly->GetPointData()->SetScalars(g.colors);
                g.mapper->SetScalarModeToUsePointData();
                g.mapper->ScalarVisibilityOn();
            } else {
                g.poly->GetPointData()->SetScalars(nullptr);
                g.mapper->ScalarVisibilityOff();
                g.actor->GetProperty()->SetColor(f.color_r, f.color_g, f.color_b);
            }

            // 点渲染大小：优先 Size (m)（按当前相机距离换算像素），否则像素。
            // 换算依据：位于距离 d 的 1m 物长 = 屏幕高 / (2*d*tan(fov/2)) 像素。
            int ps = f.size_pixels >= 1 ? f.size_pixels : 2;
            if (f.size_m > 0.0) {
                auto* cam = renderer_->GetActiveCamera();
                const double dist = cam->GetDistance();
                const int* sz = renderer_->GetSize();
                if (dist > 1e-6 && sz[1] > 0) {
                    const double fov_rad = cam->GetViewAngle() * 3.141592653589793 / 180.0;
                    const double px_per_m = (double)sz[1] /
                                            (2.0 * dist * std::tan(fov_rad / 2.0));
                    ps = (int)std::lround(f.size_m * px_per_m);
                    if (ps < 1)
                        ps = 1;
                }
            }
            g.actor->GetProperty()->SetPointSize(ps);
            g.poly->Modified();

            // 首次建组时接线并挂到渲染器（此前单 actor 的接线在构造里做，
            // 改为按话题动态建组后必须在这里完成 poly/mapper/actor 组装）
            if (!g.in_scene) {
                g.poly->SetPoints(g.points);
                g.poly->SetVerts(g.cells);
                g.mapper->SetInputData(g.poly);
                g.actor->SetMapper(g.mapper);
                g.actor->GetProperty()->SetPointSize(2);
                g.actor->GetProperty()->SetColor(0.85, 0.62, 0.20);  // 暖橙初始值
                renderer_->AddActor(g.actor);
                g.in_scene = true;
            }
        }

        if (!frames.empty() && !framed_) {
            // 首批点云进入后调整相机对准整个场景
            renderer_->ResetCamera();
            renderer_->ResetCameraClippingRange();
            framed_ = true;
        }
        win_->Render();
#endif
    }

    void refresh()
    {
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
        if (win_)
            win_->Render();
#endif
    }

protected:
    // 交互门禁：只有本视口内真实按下过鼠标按钮，才允许把带按钮的移动事件
    // 交给 VTK 交互器；外部按着拖入、或上次松开落在视口外导致的残留按钮
    // 状态一律在 MouseMove 阶段吞掉，防止鼠标一进入 3D 区域就凭空旋转/缩放。
    bool eventFilter(QObject* obj, QEvent* ev) override
    {
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
        if (obj == view_) {
            switch (ev->type()) {
            case QEvent::MouseButtonPress:
                pressed_in_view_ = true;
                break;
            case QEvent::MouseButtonDblClick:
                // 双击恢复俯视初始视角：相机沿 +Z 从高处垂直看向 xy 地平面
                // （网格所在平面），世界 +Y 恰好朝向屏幕上方。
                pressed_in_view_ = false;
                {
                    renderer_->ResetCamera();   // 先对准场景包围盒，取得合适视距
                    auto* cam = renderer_->GetActiveCamera();
                    const double dist = cam->GetDistance();
                    const double* f = cam->GetFocalPoint();
                    cam->SetPosition(f[0], f[1], f[2] + dist);   // +Z 高处垂直俯视
                    cam->SetViewUp(0.0, 1.0, 0.0);               // 屏幕上方 = +Y
                    renderer_->ResetCameraClippingRange();
                    if (win_)
                        win_->Render();
                }
                return true;   // 吞掉双击，避免 VTK 把它当成下一次拖拽的起点
            case QEvent::MouseButtonRelease:
                pressed_in_view_ = false;
                break;
            case QEvent::MouseMove:
                // 未在本视口内按下，却携带左键状态（外部按着拖入/残留）：
                // 吞掉本次移动，阻止 VTK 误判为在视口内开始旋转。
                // 未按按钮的普通悬停移动照常放行，无交互副作用。
                if (!pressed_in_view_) {
                    const auto* me = static_cast<const QMouseEvent*>(ev);
                    if (me->buttons() & Qt::LeftButton)
                        return true;
                }
                break;
            case QEvent::Wheel: {
                // mac 触控板/鼠标滚轮：接管为平滑缩放。
                // 关键：丢弃惯性阶段（ScrollMomentum）的滚动事件——手指早已
                // 离开触摸板，VTK 还在按固定倍率连续 Dolly，正是"没按住也乱飞"
                // 的根源。手动滚动按 angleDelta 连续映射，避免一次一个 1.1 倍。
                auto* we = static_cast<QWheelEvent*>(ev);
#if defined(Q_OS_MAC)
                if (we->phase() == Qt::ScrollMomentum)
                    return true;   // 惯性滚轮：直接丢弃
#endif
                const double step = we->angleDelta().y();
                if (step == 0.0)
                    return true;   // 纯水平滚动：不触发缩放
                // step>0（向上滚动）= 放大；映射到 Dolly 因子并单事件限幅
                double f = std::exp(-step / 480.0);
                f = std::max(0.5, std::min(2.0, f));
                renderer_->GetActiveCamera()->Dolly(f);
                renderer_->ResetCameraClippingRange();
                if (win_)
                    win_->Render();
                return true;
            }
            case QEvent::NativeGesture: {
                // macOS 原生手势（捏合/平移/滚动）：不映射到相机操作，
                // 一律吞掉，避免被 QVTK 默认路径误解析成鼠标交互导致视角乱动。
                // 捏合缩放待手势枚举可用后接入（当前 Qt 构建无 Magnify 枚举）。
                return true;
            }
            default:
                break;
            }
        }
#else
        (void)obj;
        (void)ev;
#endif
        return QWidget::eventFilter(obj, ev);
    }

private:
#ifdef BAG_PLAYER_HAVE_VTK_VIZ
    QVTKOpenGLNativeWidget*                 view_ = nullptr;
    vtkNew<vtkGenericOpenGLRenderWindow>    win_;
    vtkNew<vtkRenderer>                     renderer_;
    // 每个 PointCloud2 话题一个几何组：独立 polydata/mapper/actor。
    // 用 unique_ptr 持有（vtkNew 不可拷贝），map 按话题索引。
    struct CloudGeom {
        vtkNew<vtkPoints>           points;
        vtkNew<vtkCellArray>        cells;
        vtkNew<vtkPolyData>         poly;
        vtkNew<vtkPolyDataMapper>   mapper;
        vtkNew<vtkActor>            actor;
        vtkNew<vtkUnsignedCharArray> colors;   // 逐点 RGB（Color Transformer 着色）
        bool in_scene = false;                 // 是否已加入 renderer_
    };
    std::map<std::string, std::unique_ptr<CloudGeom>>  geoms_;
    vtkNew<vtkPlaneSource>                  grid_plane_;   // 地面网格源（1m 网格）
    vtkNew<vtkPolyDataMapper>               grid_mapper_;
    vtkNew<vtkActor>                        grid_actor_;
    vtkNew<vtkAxesActor>                    axes_;
    bool                                    framed_ = false;
#endif
    QLabel* placeholder_ = nullptr;
    bool    pressed_in_view_ = false;   // 交互门禁：本视口内是否按下过鼠标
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
    // 自动重连生命周期标志：false = 当前订阅结束后自动重新订阅（等待新发布）；
    // true = 用户已移除/切换话题，或窗口已关闭，应停止一切后续动作。
    std::atomic<bool> cancelled{false};
};

// 顶层文件内对象指针：订阅线程的回调通过它访问 Visualize 实例。
// 用原子指针：事件回调先判空（窗口关闭后置 null），避免悬垂访问。
static std::atomic<Visualize*> g_vis{nullptr};


// ==========================================================================
// PlotChart —— 基于 QOpenGLWidget 的 GPU 折线图控件（不依赖 QtCharts，
// 仿 PlotJuggler 交互）。绘制由 OpenGL 图形引擎完成：线段/文本/填充都
// 变成 GPU 指令，数据量大时仍保持流畅（软渲染"限流"优化的基础上再换引擎）。
// 本身不订阅任何话题：数据来自 Visualize::flush 喂入的跨线程采样缓冲；
// 也可以把左侧信息栏的 Imu 字段标签直接拖入画布开始绘图——拖动 angular
// velocity / linear acceleration 自动生成 x / y / z 三条曲线，
// orientation 生成 x / y / z / w 四条。
// 渲染：深色画布 + 网格 + 自适应 Y 轴 + 最近 10s 滚动时间窗 + 右上角图例。
// 右键曲线区域可移除单条曲线或清空全部。
// ==========================================================================

// 拖放 MIME 类型：信息栏 IMU 字段标签 -> Plot 画布的自定义数据格式
static const char kPlotFieldMime[] = "application/x-rviz-plot-field";

// 单条曲线样本上限（滚动窗口：超出丢弃最旧样本，防止无界增长）
static const size_t kPlotCurveCap = 2048;
// 单条曲线单帧最多绘制的点数：超出按步长抽样，保证每帧绘制代价有界
static const size_t kMaxDrawnPoints = 900;

// 时间窗宽（秒）
static const double kPlotTimeWindow = 10.0;

// 可拖拽的 IMU 字段标签：按住左键把 (话题, 字段组) 拖入 Plot 画布。
class PlotFieldDragLabel : public QLabel
{
public:
    PlotFieldDragLabel(const QString& topic, const QString& group,
                       const QString& title, QWidget* parent = nullptr)
        : QLabel(title, parent), topic_(topic), group_(group)
    {
        setContentsMargins(6, 2, 6, 2);
        setCursor(Qt::OpenHandCursor);
        // 拖拽与文本选择语义冲突：这里只作拖拽源，不再响应复制选择
        setTextInteractionFlags(Qt::NoTextInteraction);
    }

private:
    QString payload() const
    {
        // 载荷为两行文本：话题名 \n 字段组名（dropEvent 解析）
        return topic_ + QLatin1Char('\n') + group_;
    }
    QPixmap dragPixmap() const
    {
        QPixmap pm(240, 22);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setPen(QColor(0xd7, 0xda, 0xe0));
        p.drawText(QRectF(0, 0, 240, 22), Qt::AlignVCenter | Qt::AlignLeft, text());
        return pm;
    }

protected:
    void mousePressEvent(QMouseEvent* e) override
    {
        if (e->button() == Qt::LeftButton)
            press_pos_ = e->pos();
        QLabel::mousePressEvent(e);
        e->accept();   // 拦截：避免事件冒泡给树控件（选中/框选/自动滚动）拖慢拖拽
    }
    void mouseMoveEvent(QMouseEvent* e) override
    {
        if ((e->buttons() & Qt::LeftButton) && !press_pos_.isNull() &&
            (e->pos() - press_pos_).manhattanLength() >=
                QApplication::startDragDistance()) {
            QDrag* drag = new QDrag(this);
            QMimeData* md = new QMimeData;
            md->setData(QLatin1String(kPlotFieldMime), payload().toUtf8());
            drag->setMimeData(md);
            drag->setPixmap(dragPixmap());
            drag->exec(Qt::CopyAction);
            press_pos_ = QPoint();
        }
        QLabel::mouseMoveEvent(e);
        e->accept();
    }
    void mouseReleaseEvent(QMouseEvent* e) override
    {
        press_pos_ = QPoint();
        QLabel::mouseReleaseEvent(e);
        e->accept();
    }

private:
    QString topic_;
    QString group_;
    QPoint press_pos_;
};

class PlotChart : public QOpenGLWidget
{
public:
    explicit PlotChart(QWidget* parent = nullptr) : QOpenGLWidget(parent)
    {
        setMinimumSize(320, 180);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        setAcceptDrops(true);
        // 显式请求 OpenGL 3.3 Core + 4x MSAA：原生 GL_LINE_STRIP 与
        // QPainter 的 GL 图形引擎在同一上下文中工作，MSAA 负责线条抗锯齿
        QSurfaceFormat fmt = format();
        fmt.setVersion(3, 3);
        fmt.setProfile(QSurfaceFormat::CoreProfile);
        fmt.setSamples(4);
        setFormat(fmt);
    }

    // 添加一条曲线（dropEvent 按字段组分分量逐个调用；重复添加忽略）
    void addField(const QString& topic, const QString& field)
    {
        const std::string t = topic.toStdString();
        const std::string f = field.toStdString();
        for (const auto& cur : curves_)
            if (cur.topic == t && cur.field == f)
                return;
        Curve cur;
        cur.topic = t;
        cur.field = f;
        cur.label = topic + QStringLiteral(" \u00b7 ") + field;
        cur.color = colorForAxis(f);
        curves_.push_back(std::move(cur));
        update();
    }

    // 移除指定话题的所有曲线（Remove / 切换话题时由主线程调用）
    void removeFieldTopic(const QString& topic)
    {
        const std::string t = topic.toStdString();
        const size_t before = curves_.size();
        curves_.erase(std::remove_if(curves_.begin(), curves_.end(),
                                     [t](const Curve& c) { return c.topic == t; }),
                      curves_.end());
        if (curves_.size() != before)
            update();
    }

    // 主线程 flush：把新到的采样按 (topic, field) 追加进匹配曲线
    void feed(const std::map<std::pair<std::string, std::string>,
                             std::vector<std::pair<double, double>>>& samples)
    {
        bool touched = false;
        for (auto& cur : curves_) {
            const auto it = samples.find(std::make_pair(cur.topic, cur.field));
            if (it == samples.end() || it->second.empty())
                continue;
            for (const auto& s : it->second) {
                cur.t.push_back(s.first);
                cur.v.push_back(s.second);
            }
            const size_t n = cur.t.size();
            if (n > kPlotCurveCap) {   // 超过上限丢弃最旧样本
                const size_t over = n - kPlotCurveCap;
                cur.t.erase(cur.t.begin(), cur.t.begin() + (ptrdiff_t)over);
                cur.v.erase(cur.v.begin(), cur.v.begin() + (ptrdiff_t)over);
            }
            touched = true;
        }
        if (touched)
            update();
    }

    // 清空全部曲线（右键菜单项）
    void clearAll()
    {
        if (!curves_.empty()) {
            curves_.clear();
            update();
        }
    }

    // 清空指定话题的全部样本数据（保留曲线定义与图例）。
    // 自动重连循环在新一轮播放开始时调用：新播放的时间戳从 0 重新计时，
    // 若不清理会把上一轮的旧曲线与新一轮数据叠加在一起。
    void clearTopicData(const QString& topic)
    {
        const std::string t = topic.toStdString();
        bool touched = false;
        for (auto& cur : curves_)
            if (cur.topic == t && (!cur.t.empty() || !cur.v.empty())) {
                cur.t.clear();
                cur.v.clear();
                touched = true;
            }
        if (touched)
            update();
    }

protected:
    void dragEnterEvent(QDragEnterEvent* e) override
    {
        if (e->mimeData()->hasFormat(QLatin1String(kPlotFieldMime))) {
            dragging_ = true;
            update();
            e->acceptProposedAction();
        }
    }
    void dragMoveEvent(QDragMoveEvent* e) override
    {
        if (e->mimeData()->hasFormat(QLatin1String(kPlotFieldMime)))
            e->acceptProposedAction();
    }
    void dragLeaveEvent(QDragLeaveEvent* /*e*/) override
    {
        if (dragging_) {
            dragging_ = false;
            update();
        }
    }
    void dropEvent(QDropEvent* e) override
    {
        dragging_ = false;
        const QByteArray data = e->mimeData()->data(QLatin1String(kPlotFieldMime));
        const QStringList lines = QString::fromUtf8(data).split(
            QLatin1Char('\n'), Qt::SkipEmptyParts);
        if (lines.size() < 2)
            return;
        const QString topic = lines[0].trimmed();
        const QString group = lines[1].trimmed();
        const char* comps = nullptr;
        if (group == QLatin1String("orientation"))
            comps = "xyzw";
        else if (group == QLatin1String("angular_velocity"))
            comps = "xyz";
        else if (group == QLatin1String("linear_acceleration"))
            comps = "xyz";
        if (!comps)
            return;
        for (const char* pi = comps; *pi; ++pi)
            addField(topic, group + QLatin1Char('.') + QLatin1Char(*pi));
        e->acceptProposedAction();
    }

    // 点击右上角图例（折线信息）即可显示/隐藏对应曲线；
    // 右键菜单仅保留"清空所有曲线"。
    void mousePressEvent(QMouseEvent* e) override
    {
        if (e->button() == Qt::LeftButton) {
            const QPointF pos = e->pos();
            for (size_t i = 0; i < legend_rects_.size() && i < curves_.size(); ++i) {
                if (legend_rects_[i].contains(pos)) {
                    curves_[i].visible = !curves_[i].visible;
                    update();
                    e->accept();
                    return;
                }
            }
        }
        QOpenGLWidget::mousePressEvent(e);
    }

    void contextMenuEvent(QContextMenuEvent* e) override
    {
        if (curves_.empty())
            return;
        QMenu menu(this);
        QAction* clear = menu.addAction(QStringLiteral("\u6e05\u7a7a\u6240\u6709\u66f2\u7ebf"));
        connect(clear, &QAction::triggered, this, [this]() { clearAll(); });
        if (curves_.size() > 1) {
            menu.addSeparator();
            QActionGroup* grp = new QActionGroup(&menu);
            grp->setExclusive(true);
            QAction* off = menu.addAction(QStringLiteral("\u53d6\u6d88\u5206\u5272"));
            off->setCheckable(true);
            off->setChecked(split_ == PlotSplit::None);
            grp->addAction(off);
            QAction* hs = menu.addAction(QStringLiteral("\u6c34\u5e73\u5206\u5272\uff08\u4e0a\u4e0b\u591a\u884c\uff09"));
            hs->setCheckable(true);
            hs->setChecked(split_ == PlotSplit::Horizontal);
            grp->addAction(hs);
            QAction* vs = menu.addAction(QStringLiteral("\u5782\u76f4\u5206\u5272\uff08\u5de6\u53f3\u591a\u5217\uff09"));
            vs->setCheckable(true);
            vs->setChecked(split_ == PlotSplit::Vertical);
            grp->addAction(vs);
            connect(off, &QAction::triggered, this, [this] {
                split_ = PlotSplit::None;
                update();
            });
            connect(hs, &QAction::triggered, this, [this] {
                split_ = PlotSplit::Horizontal;
                update();
            });
            connect(vs, &QAction::triggered, this, [this] {
                split_ = PlotSplit::Vertical;
                update();
            });
        }
        menu.exec(e->globalPos());
    }

    void paintGL() override
    {
        QPainter p0(this);
        p0.setRenderHint(QPainter::Antialiasing, true);
        const QRectF r = QRectF(rect());
        if (r.width() < 60 || r.height() < 40)
            return;
        p0.fillRect(r, QColor(0x18, 0x1c, 0x20));
        p0.end();

        // ---- 时间窗口（全局共享）：右端 = 最新样本。数据不足一个滚动窗口时
        // 缩到实际跨度（留 15% 边距），曲线铺满横轴而不是挤在一侧 ----
        double tEnd = -std::numeric_limits<double>::max();
        double tBeg = std::numeric_limits<double>::max();
        size_t total = 0;
        for (const auto& cur : curves_) {
            if (!cur.visible)
                continue;
            total += cur.t.size();
            if (!cur.t.empty()) {
                if (cur.t.back() > tEnd)
                    tEnd = cur.t.back();
                if (cur.t.front() < tBeg)
                    tBeg = cur.t.front();
            }
        }
        const bool anyData = total > 0 &&
                             tEnd > -std::numeric_limits<double>::max() / 2.0;
        double win = kPlotTimeWindow;
        if (anyData) {
            const double span = std::max(tEnd - tBeg, 0.0);
            if (span > 0.0 && span < win)
                win = std::max(span, 0.05);
        }
        const double tLeft = anyData ? tEnd - win : 0.0;

        // ---- 分割布局：行 x 列网格。水平=上下多行，垂直=左右多列，
        // 每条曲线独占一格，共享时间轴、各自 Y 自适应 ----
        const size_t ncur = curves_.size();
        const double padL = 56, padT = 14, padR = 12, padB = 22;
        const QRectF chart = r.adjusted(padL, padT, -padR, -padB);
        if (chart.width() < 20 || chart.height() < 20)
            return;
        const size_t ncols = (split_ == PlotSplit::Vertical && ncur > 0) ? ncur : 1;
        const size_t nrows = (split_ == PlotSplit::Horizontal && ncur > 0) ? ncur : 1;
        const double cw = chart.width() / (double)ncols;
        const double chh = chart.height() / (double)nrows;
        legend_rects_.clear();

        for (size_t rw = 0; rw < nrows; ++rw) {
            for (size_t cl = 0; cl < ncols; ++cl) {
                const QRectF cell(chart.left() + cl * cw, chart.top() + rw * chh,
                                  cw, chh);
                // 本格覆盖的曲线区间（单图模式含全部曲线）
                const size_t beg = (split_ == PlotSplit::None) ? 0 : cl + rw;
                const size_t num = (split_ == PlotSplit::None) ? ncur : 1;
                // 子图内边距：窄格等比收缩，避免刻度文字互相挤压
                const double l = std::min(padL, cw * 0.32);
                const double t = std::min(padT, chh * 0.18);
                const double rr = std::min(padR, cw * 0.10);
                const double b = std::min(padB, chh * 0.16);
                const QRectF sub = cell.adjusted(l, t, -rr, -b);
                if (sub.width() < 6 || sub.height() < 6)
                    continue;

                // ---- 本格 Y 轴自适应（只统计本格曲线的窗口内有限值）----
                double yLo = std::numeric_limits<double>::max();
                double yHi = -std::numeric_limits<double>::max();
                for (size_t i = beg; i < beg + num; ++i) {
                    const Curve& cur = curves_[i];
                    if (!cur.visible)
                        continue;
                    const size_t n = cur.t.size();
                    size_t start = 0;
                    if (anyData)
                        while (start < n && cur.t[start] < tLeft)
                            ++start;
                    for (size_t k = start; k < n; ++k) {
                        const double v = cur.v[k];
                        if (std::isfinite(v)) {
                            yLo = std::min(yLo, v);
                            yHi = std::max(yHi, v);
                        }
                    }
                }
                if (yLo > yHi) {
                    yLo = 0.0;
                    yHi = 1.0;
                }
                if (yHi - yLo < 1e-12) {   // 常值曲线也要有线
                    yLo -= 0.5;
                    yHi += 0.5;
                }
                const double padY = (yHi - yLo) * 0.1;
                yLo -= padY;
                yHi += padY;

                // ---- 网格 + 刻度 ----
                QPainter p(this);
                p.setRenderHint(QPainter::Antialiasing, true);
                p.setPen(QColor(0x28, 0x2d, 0x33));
                for (int i = 0; i <= 4; ++i) {
                    const double fy = sub.top() + sub.height() * i / 4.0;
                    p.drawLine(QPointF(sub.left(), fy), QPointF(sub.right(), fy));
                }
                for (int i = 1; i < 6; ++i) {
                    const double fx = sub.left() + sub.width() * i / 6.0;
                    p.drawLine(QPointF(fx, sub.top()), QPointF(fx, sub.bottom()));
                }
                p.setPen(QColor(0x6f, 0x76, 0x7d));
                for (int i = 0; i <= 4; ++i) {
                    const double fy = sub.top() + sub.height() * i / 4.0;
                    const double value = yHi - (yHi - yLo) * i / 4.0;
                    p.drawText(QRectF(cell.left(), fy - 8, l - 8, 16),
                               Qt::AlignRight | Qt::AlignVCenter, formatNumber(value));
                }
                if (anyData && rw == nrows - 1) {   // X 轴刻度只在最后一行画
                    for (int i = 0; i <= 6; ++i) {
                        const double fx = sub.left() + sub.width() * i / 6.0;
                        const double rel = (i / 6.0 - 1.0) * win;
                        p.drawText(QRectF(fx - 20, sub.bottom() + 3, 40, 14),
                                   Qt::AlignHCenter | Qt::AlignTop, formatRelative(rel));
                    }
                }

                // ---- 空态 / 拖拽悬停提示（只画在首格）----
                if (curves_.empty()) {
                    p.setPen(QColor(0x5f, 0x66, 0x6d));
                    p.drawText(chart, Qt::AlignCenter,
                               QStringLiteral("\u62d6\u52a8\u5de6\u4fa7 Imu \u4fe1\u606f\u680f\u7684\u5b57\u6bb5\u5230\u6b64\u5904\u7ed8\u56fe\n\u4f8b\u5982\u62d6\u52a8 angular velocity \u751f\u6210 x/y/z \u4e09\u6761\u66f2\u7ebf"));
                } else if (dragging_ && rw == 0 && cl == 0) {
                    p.setPen(QColor(0x2f, 0x6f, 0xbf));
                    p.drawRect(chart.adjusted(0, 0, -1, -1));
                }
                p.end();

                // ---- 曲线：原生 OpenGL（只画本格的曲线）----
                render_curves_native(sub, tLeft, win, yLo, yHi, anyData, beg, num);

                // ---- 图例（本格曲线的图例叠在本格右上角）----
                if (!curves_.empty()) {
                    QPainter p2(this);
                    p2.setRenderHint(QPainter::Antialiasing, true);
                    const QFontMetrics fm = p2.fontMetrics();
                    int ly = (int)sub.top() + 4;
                    for (size_t i = beg; i < beg + num; ++i) {
                        const Curve& cur = curves_[i];
                        const int w = fm.horizontalAdvance(cur.label) + 18;
                        const QRectF lr(sub.right() - w - 6, ly, w, 16);
                        legend_rects_.push_back(lr);
                        p2.fillRect(lr, QColor(0, 0, 0, 130));
                        p2.setBrush(QBrush());
                        p2.drawRect(QRectF(lr.left() + 3, lr.top() + 4, 9, 9));
                        p2.fillRect(QRectF(lr.left() + 4, lr.top() + 5, 7, 7),
                                    cur.visible ? cur.color : QColor(0x55, 0x5a, 0x60));
                        p2.setPen(cur.visible ? QColor(0xe8, 0xe8, 0xe8)
                                              : QColor(0x77, 0x7c, 0x82));
                        p2.drawText(QRectF(lr.left() + 15, lr.top(), lr.width() - 19, 16),
                                    Qt::AlignLeft | Qt::AlignVCenter, cur.label);
                        if (!cur.visible)   // 隐藏的曲线：文字加删除线
                            p2.drawLine(QPointF(lr.left() + 15, ly + 8.5),
                                        QPointF(lr.right() - 3, ly + 8.5));
                        ly += 18;
                    }
                }
            }
        }
    }

private:
    // 曲线：话题 + 字段 + 样本滚动窗口（flush 喂入，仅主线程读/绘）
    struct Curve {
        std::string topic;
        std::string field;
        QString label;
        QColor color;
        bool visible = true;   // 图例点击切换：false 时不绘制
        std::deque<double> t;   // 时间（秒）
        std::deque<double> v;   // 采样值
    };
    std::vector<Curve> curves_;
    std::vector<QRectF> legend_rects_;   // 图例点击命中区（与曲线顺序一致）
    enum class PlotSplit { None, Horizontal, Vertical };
    PlotSplit split_ = PlotSplit::None;   // 右键菜单：水平/垂直分割，每条曲线一子图
    bool dragging_ = false;

    // ---- 原生 OpenGL：VBO + GL_LINE_STRIP（仿 Pangolin）----
    void initializeGL() override
    {
        static const char kVert[] =
            "#version 330 core\n"
            "in vec2 aPos;\n"
            "uniform vec2 uSize;\n"
            "void main() {\n"
            "    vec2 ndc = vec2(aPos.x / uSize.x * 2.0 - 1.0,\n"
            "                    1.0 - aPos.y / uSize.y * 2.0);\n"
            "    gl_Position = vec4(ndc, 0.0, 1.0);\n"
            "}\n";
        static const char kFrag[] =
            "#version 330 core\n"
            "uniform vec4 uColor;\n"
            "out vec4 fragColor;\n"
            "void main() { fragColor = uColor; }\n";

        delete plot_prog_;
        plot_prog_ = new QOpenGLShaderProgram(this);
        plot_prog_->addShaderFromSourceCode(QOpenGLShader::Vertex, kVert);
        plot_prog_->addShaderFromSourceCode(QOpenGLShader::Fragment, kFrag);
        plot_prog_->bindAttributeLocation("aPos", 0);
        plot_prog_->link();
        plot_vbo_.create();
        plot_vbo_.setUsagePattern(QOpenGLBuffer::StreamDraw);
        plot_vao_.create();
        plot_vao_.bind();
        plot_vbo_.bind();
        QOpenGLContext::currentContext()->functions()
            ->glEnableVertexAttribArray(0);
        QOpenGLContext::currentContext()->functions()->glVertexAttribPointer(
            0, 2, GL_FLOAT, GL_FALSE, 0, nullptr);
        plot_vbo_.release();
        plot_vao_.release();
    }

    void render_curves_native(const QRectF& chart, double tLeft, double win,
                              double yLo, double yHi, bool anyData,
                              size_t beg = 0, size_t num = (size_t)-1)
    {
        if (curves_.empty() || !plot_prog_)
            return;
        QOpenGLFunctions* f = QOpenGLContext::currentContext()->functions();
        const double dpr = devicePixelRatioF();
        f->glViewport(0, 0, (GLsizei)(width() * dpr),
                      (GLsizei)(height() * dpr));
        f->glDisable(GL_DEPTH_TEST);
        f->glEnable(GL_BLEND);
        f->glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        f->glLineWidth(1.0f);   // macOS Core Profile 的线宽上限即 1.0，MSAA 负责平滑

        plot_prog_->bind();
        plot_prog_->setUniformValue("uSize",
                                    QVector2D((float)width(), (float)height()));
        plot_vao_.bind();

        std::vector<float> pts;
        pts.reserve(2 * kMaxDrawnPoints + 8);
        const double denom = std::max(win, 1e-9);
        const size_t nmax = (num == (size_t)-1) ? curves_.size() : beg + num;
        for (size_t ci = beg; ci < nmax; ++ci) {
            const Curve& cur = curves_[ci];
            if (!cur.visible)
                continue;
            const size_t n = cur.t.size();
            if (n < 2)
                continue;
            size_t start = 0;
            if (anyData)
                while (start < n && cur.t[start] < tLeft)
                    ++start;
            const size_t count = n - start;
            if (count < 2)
                continue;
            const size_t stride = (count + kMaxDrawnPoints - 1) / kMaxDrawnPoints;
            pts.clear();
            for (size_t i = start; i < n; i += stride) {
                const double v = cur.v[i];
                if (!std::isfinite(v))
                    continue;   // 非有限值不参与连线
                pts.push_back((float)(
                    chart.left() + (cur.t[i] - tLeft) / denom * chart.width()));
                pts.push_back((float)(
                    chart.bottom() - (v - yLo) / (yHi - yLo) * chart.height()));
            }
            // 步长抽样可能跳过最新样本点，导致曲线右端不到最新时刻。
            // 末点必须入列：保证曲线右端始终到达窗口右缘。
            if ((n - 1 - start) % stride != 0) {
                const size_t last = n - 1;
                const double v = cur.v[last];
                if (std::isfinite(v)) {
                    pts.push_back((float)(
                        chart.left() + (cur.t[last] - tLeft) / denom * chart.width()));
                    pts.push_back((float)(
                        chart.bottom() - (v - yLo) / (yHi - yLo) * chart.height()));
                }
            }
            const GLsizei vcount = (GLsizei)(pts.size() / 2);
            if (vcount < 2)
                continue;
            const QColor& cq = cur.color;
            plot_prog_->setUniformValue(
                "uColor",
                QVector4D((float)cq.redF(), (float)cq.greenF(), (float)cq.blueF(),
                          (float)cq.alphaF()));
            plot_vbo_.bind();
            plot_vbo_.allocate(pts.data(), (GLint)(pts.size() * sizeof(float)));
            f->glDrawArrays(GL_LINE_STRIP, 0, vcount);
            plot_vbo_.release();
        }

        plot_vao_.release();
        plot_prog_->release();
    }

    QOpenGLShaderProgram* plot_prog_ = nullptr;
    QOpenGLBuffer plot_vbo_;
    QOpenGLVertexArrayObject plot_vao_;

    static QColor colorForAxis(const std::string& field)
    {
        if (!field.empty())
            switch (field.back()) {
            case 'x': return QColor(0xe5, 0x6a, 0x6a);   // 红
            case 'y': return QColor(0x6a, 0xc9, 0x6a);   // 绿
            case 'z': return QColor(0x63, 0x98, 0xe0);   // 蓝
            case 'w': return QColor(0xe8, 0xa6, 0x5c);   // 橙
            default: break;
            }
        static const QColor pool[] = {QColor(0x2f, 0x6f, 0xbf),
                                      QColor(0xa5, 0x5a, 0xd0),
                                      QColor(0x57, 0xb8, 0xb8),
                                      QColor(0xc9, 0x8a, 0x4e)};
        static int pick = 0;
        return pool[(pick++) % 4];
    }

    static QString formatNumber(double v)
    {
        const double av = std::fabs(v);
        if (av >= 100.0)  return QString::number(v, 'f', 0);
        if (av >= 1.0)    return QString::number(v, 'f', 1);
        if (av >= 0.01)   return QString::number(v, 'f', 2);
        return QString::number(v, 'f', 3);
    }

    static QString formatRelative(double rel)
    {
        if (rel >= -10.0)
            return QString::number(rel, 'f', 1) + QStringLiteral("s");
        return QString::number(rel, 'f', 0) + QStringLiteral("s");
    }
};

// ==========================================================================
// TopicPickerDialog —— Add 按钮弹出的子窗口：列出发布端当前所有可用 topic。
// 枚举（空订阅握手）在后台线程完成（见 Visualize::show_topic_picker），
// 本对话框只展示结果；双击某一行即把该 topic 加入主窗口订阅列表并关闭。
// ==========================================================================
class TopicPickerDialog : public QDialog
{
public:
    // 打开时扫描未必有结果：列表先空白并提示 Scanning…，后台扫描线程
    // 完成后再由主线程回调 set_topics 一次性填充（无话题也不关闭窗口，
    // 只是列表为空）。subscribed：已在订阅列表中的话题置灰不可重复添加。
    explicit TopicPickerDialog(QWidget* parent = nullptr)
        : QDialog(parent)
    {
        setWindowTitle(QStringLiteral("Add"));
        resize(480, 560);

        QVBoxLayout* lay = new QVBoxLayout(this);

        // 两个标签页：Add Topic（默认）/ Add Widget
        QTabWidget* tabs = new QTabWidget(this);

        // ---------------- Tab 1: Add Topic（原有行为）----------------
        QWidget* topic_page = new QWidget(tabs);
        QVBoxLayout* tl = new QVBoxLayout(topic_page);
        tl->setContentsMargins(4, 4, 4, 4);

        tree_ = new QTreeWidget(topic_page);
        tree_->setColumnCount(2);
        tree_->setHeaderLabels({QStringLiteral("Topic"), QStringLiteral("Datatype")});
        tree_->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
        tree_->header()->setSectionResizeMode(1, QHeaderView::Stretch);
        tree_->setRootIsDecorated(false);
        tree_->setAlternatingRowColors(true);
        tl->addWidget(tree_, 1);

        hint_ = new QLabel(QStringLiteral("Scanning topics…"), topic_page);
        hint_->setAlignment(Qt::AlignCenter);
        tl->addWidget(hint_);

        tabs->addTab(topic_page, QStringLiteral("Add Topic"));

        // ---------------- Tab 2: Add Widget（Plot 组件）----------------
        QWidget* widget_page = new QWidget(tabs);
        QVBoxLayout* wl = new QVBoxLayout(widget_page);
        wl->setContentsMargins(8, 8, 8, 8);
        wl->setSpacing(6);

        QListWidget* widget_list = new QListWidget(widget_page);
        QListWidgetItem* plot_item =
            new QListWidgetItem(QStringLiteral("Plot ─ 折线图"),
                                widget_list);
        plot_item->setData(Qt::UserRole, QStringLiteral("plot"));
        widget_list->setCurrentRow(0);
        wl->addWidget(widget_list, 1);

        tabs->addTab(widget_page, QStringLiteral("Add Widget"));

        lay->addWidget(tabs, 1);

        QPushButton* close_btn = new QPushButton(QStringLiteral("Close"), this);
        lay->addWidget(close_btn, 0, Qt::AlignRight);
        connect(close_btn, &QPushButton::clicked, this, &QDialog::accept);

        // 双击 Widget 列表项：按类型创建对应窗口（当前支持 Plot）
        auto add_selected_widget = [this, widget_list]() {
            const QString kind = widget_list->currentItem()
                                     ? widget_list->currentItem()->data(Qt::UserRole).toString()
                                     : QString();
            Visualize* v = g_vis.load(std::memory_order_relaxed);
            if (!v)
                return;
            if (kind == QStringLiteral("plot"))
                v->add_plot();
            accept();
        };
        connect(widget_list, &QListWidget::itemDoubleClicked, this,
                [add_selected_widget](QListWidgetItem*) { add_selected_widget(); });

        connect(tree_, &QTreeWidget::itemDoubleClicked, this,
                [this](QTreeWidgetItem* item, int) {
                    if (!item || item->isDisabled())
                        return;   // 已订阅的话题：置灰不可再加
                    Visualize* v = g_vis.load(std::memory_order_relaxed);
                    if (v)
                        v->add_topic(item->text(0));
                    accept();
                });
    }

    // 主线程回调：扫描结果就绪后清空并按结果重建列表（结果为空则提示）。
    void set_topics(const std::vector<std::pair<std::string, std::string>>& topics,
                    const std::set<std::string>& subscribed)
    {
        tree_->clear();
        for (const auto& kv : topics) {
            QTreeWidgetItem* it = new QTreeWidgetItem(tree_);
            it->setText(0, QString::fromStdString(kv.first));
            it->setText(1, QString::fromStdString(kv.second));
            if (subscribed.count(kv.first)) {   // 已订阅：置灰不可重复添加
                it->setDisabled(true);
                it->setForeground(0, QColor(Qt::gray));
                it->setForeground(1, QColor(Qt::gray));
            }
        }
        if (topics.empty())
            hint_->setText(QStringLiteral("no topics available (publisher offline?)"));
        else
            hint_->setText(
                QStringLiteral("Double-click a topic to add it to the list."));
    }

private:
    QTreeWidget* tree_ = nullptr;
    QLabel* hint_ = nullptr;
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
    } else if (raw.data_type == "sensor_msgs/Imu") {
        bag_player::Imu m;
        if (sub.decode(raw, m)) {
            v->on_imu(QString::fromStdString(m.topic),
                      m.orientation_x, m.orientation_y,
                      m.orientation_z, m.orientation_w,
                      m.angular_velocity_x, m.angular_velocity_y,
                      m.angular_velocity_z,
                      m.linear_acceleration_x, m.linear_acceleration_y,
                      m.linear_acceleration_z,
                      m.sec, m.nsec);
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
            // 与 to_pcl_cloud 同规则逐点解析，并额外提取每点强度/颜色，
            // 供 3D 视图 Color Transformer（Intensity / RGB8 …）使用。
            std::vector<float> xyz, intensity;
            std::vector<uint32_t> rgba;
            const size_t pts = bag_player::to_pc_cols(m, xyz, intensity, rgba);
            if (pts > 0)
                v->on_pointcloud(QString::fromStdString(m.topic),
                                 xyz, intensity, rgba);
        }
#endif
    }
}

// ==========================================================================
// Visualize —— 仿 rviz 主窗口（本类自身即顶层 QMainWindow，见头文件说明）
// ==========================================================================
// ==========================================================================
// 深色主题 QSS（美化版）：由 Visualize::set_theme(true) 经 qApp 全局应用，
// 覆盖主窗口、Add 弹窗与浮动/停靠面板，与右侧 3D 视图的深灰背景
// （渲染器背景 0.10/0.10/0.11）配套。元素级 setStyleSheet
// （Color 取色按钮、图像画布等）优先级更高，不受本主题影响。
// set_theme(false) 时清空全局 QSS，恢复系统原版外观。
// ==========================================================================
static const char kAppQss[] = R"QSS(
QMainWindow, QDialog, QDockWidget {
    background-color: #232629;
    color: #d7dae0;
}
QWidget {
    color: #d7dae0;
}

QMenuBar {
    background-color: #26292d;
}
QMenuBar::item {
    padding: 5px 12px;
    background: transparent;
}
QMenuBar::item:selected {
    background: #2f6fbf;
    color: #ffffff;
}
QMenu {
    background-color: #2b2f33;
    border: 1px solid #3f454b;
}
QMenu::item {
    padding: 5px 24px 5px 12px;
}
QMenu::item:selected {
    background: #2f6fbf;
    color: #ffffff;
}

QTreeWidget, QTreeView {
    background: #1b1e21;
    alternate-background-color: #202327;
    border: none;
    outline: none;
}
QTreeView::item {
    padding: 2px 3px;
}
QTreeView::item:hover {
    background: #262a2e;
}
QTreeView::item:selected {
    background: #2f6fbf;
    color: #ffffff;
}
QHeaderView::section {
    background-color: #2b2f33;
    color: #9aa0a8;
    padding: 5px 8px;
    border: none;
    border-right: 1px solid #1b1e21;
    border-bottom: 1px solid #1b1e21;
}

QPushButton {
    background-color: #2f3439;
    color: #d7dae0;
    border: 1px solid #3f454b;
    border-radius: 5px;
    padding: 4px 12px;
    min-height: 20px;
}
QPushButton:hover {
    background-color: #3a4046;
    border-color: #2f6fbf;
}
QPushButton:pressed {
    background-color: #33414f;
}
QPushButton:disabled {
    color: #6a7076;
    border-color: #33383d;
}

QComboBox {
    background-color: #262a2e;
    border: 1px solid #3a3f45;
    border-radius: 4px;
    padding: 2px 6px;
    min-height: 20px;
}
QComboBox:hover {
    border-color: #2f6fbf;
}
QComboBox QAbstractItemView {
    background-color: #2b2f33;
    border: 1px solid #3f454b;
    selection-background-color: #2f6fbf;
    selection-color: #ffffff;
}
QComboBox::drop-down {
    border: none;
    width: 20px;
}

QSpinBox, QDoubleSpinBox {
    background-color: #262a2e;
    border: 1px solid #3a3f45;
    border-radius: 4px;
    padding: 1px 6px;
    min-height: 20px;
}
QSpinBox:hover, QDoubleSpinBox:hover {
    border-color: #2f6fbf;
}
QSpinBox::up-button, QDoubleSpinBox::up-button,
QSpinBox::down-button, QDoubleSpinBox::down-button {
    background-color: #2f3439;
    border: none;
    width: 16px;
}
QSpinBox::up-button:hover, QDoubleSpinBox::up-button:hover,
QSpinBox::down-button:hover, QDoubleSpinBox::down-button:hover {
    background-color: #3a4046;
}

QLabel {
    background: transparent;
}
QLabel#status_label {
    background: #1b1e21;
    color: #9aa0a8;
    padding: 3px 8px;
    border-top: 1px solid #2b2f33;
}

QDockWidget {
    font-weight: bold;
}
QDockWidget::title {
    background-color: #2b2f33;
    color: #d7dae0;
    font-weight: normal;
    padding: 5px 10px;
    border-bottom: 1px solid #1b1e21;
}

QToolTip {
    background: #2b2f33;
    color: #d7dae0;
    border: 1px solid #3f454b;
}

QScrollBar:vertical {
    background: transparent;
    width: 10px;
    margin: 2px;
}
QScrollBar::handle:vertical {
    background: #3a4046;
    border-radius: 5px;
    min-height: 24px;
}
QScrollBar::handle:vertical:hover {
    background: #4a525a;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0;
}
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {
    background: transparent;
}
QScrollBar:horizontal {
    background: transparent;
    height: 10px;
    margin: 2px;
}
QScrollBar::handle:horizontal {
    background: #3a4046;
    border-radius: 5px;
    min-width: 24px;
}
QScrollBar::handle:horizontal:hover {
    background: #4a525a;
}
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {
    width: 0;
}
)QSS";

// 主题配置持久化文件：用户配置目录 / bag_reader.ini，键 ui/theme_dark
static QString theme_config_path()
{
    return QStandardPaths::writableLocation(QStandardPaths::ConfigLocation)
           + QStringLiteral("/bag_reader.ini");
}

Visualize::Visualize(QWidget* parent) : QMainWindow(parent)
{
    build_ui();
}

Visualize::~Visualize() = default;

void Visualize::set_theme(bool dark)
{
    dark_theme_ = dark;
    if (dark)
        qApp->setStyleSheet(QString::fromUtf8(kAppQss));   // 深色美化版
    else
        qApp->setStyleSheet(QString());                    // 清空 QSS -> 系统原版
    QSettings settings(theme_config_path(), QSettings::IniFormat);
    settings.setValue(QStringLiteral("ui/theme_dark"), dark);
}

void Visualize::build_ui()
{
    // ---- 主题切换菜单（Theme）：深色美化版 / 系统原版，选择持久化 ----
    QSettings settings(theme_config_path(), QSettings::IniFormat);
    dark_theme_ = settings.value(QStringLiteral("ui/theme_dark"), true).toBool();
    QMenu* theme_menu = menuBar()->addMenu(QStringLiteral("Theme"));
    QAction* dark_act = theme_menu->addAction(QStringLiteral("Dark (beautified)"));
    QAction* light_act = theme_menu->addAction(QStringLiteral("Default (system)"));
    dark_act->setCheckable(true);
    light_act->setCheckable(true);
    QActionGroup* theme_grp = new QActionGroup(theme_menu);
    theme_grp->setExclusive(true);
    theme_grp->addAction(dark_act);
    theme_grp->addAction(light_act);
    connect(dark_act, &QAction::toggled, this, &Visualize::set_theme);
    if (dark_theme_)
        dark_act->setChecked(true);
    else
        light_act->setChecked(true);
    set_theme(dark_theme_);   // 应用当前主题（初值来自配置文件；运行中切换即时生效）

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
    // 点击即弹出（空白）话题窗口，扫描结果到达后异步填充；
    // 不再做"Scanning…/复原"的按钮反馈；无话题时窗口照常打开，
    // 仅列表为空并显示提示。
    auto dlg = std::make_shared<TopicPickerDialog>(this);

    std::thread([dlg]() {
        std::vector<std::pair<std::string, std::string>> topics;
        const bool ok = bag_player::Subscriber::list_all_topics(topics, 2.0);
        QMetaObject::invokeMethod(qApp, [dlg, ok, topics = std::move(topics)]() mutable {
            if (!ok)
                topics.clear();   // 扫描失败与空结果统一按"暂无话题"展示
            Visualize* v = g_vis.load(std::memory_order_relaxed);
            std::set<std::string> taken;
            if (v) {
                // 保存扫描结果：供各 Display 行的"同类型切换"下拉框使用
                std::lock_guard<std::mutex> lk(v->mtx_);
                v->available_topics_.clear();
                for (const auto& kv : topics)
                    v->available_topics_[kv.first] = kv.second;
                for (const auto& kv : v->rows_)
                    taken.insert(kv.first);
            }
            dlg->set_topics(topics, taken);   // 主线程：填充列表（可能为空）
            if (v)
                v->refresh_combos();   // 同步更新各行的下拉列表
        }, Qt::QueuedConnection);
    }).detach();

    dlg->exec();   // 模态窗口；exec 的嵌套事件循环会处理上面的入队回调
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

// ==========================================================================
// Plot 折线图浮动窗口：Add 弹窗 → Add Widget 双击添加。
// 默认停靠位置与图像窗口完全一致（左侧 Displays 下方，左下角停靠区），
// 布局规则与多图像窗口完全相同：第一个与 Displays 垂直分栏并列；已有面板
// 时参照"添加第二个图像窗口"与其垂直并列（面板总数 ≤ 2）；第三个起与
// 最近一个合并为标签页。任一面板都可拖动到上/下/左/右或脱出浮动。
// ==========================================================================
void Visualize::add_plot(const QString& title)
{
    // 标题唯一化：已有同名窗口时追加序号（Plot / Plot 2 / Plot 3 …）
    QString base = title.isEmpty() ? QStringLiteral("Plot") : title;
    QString t = base;
    int seq = 2;
    const auto taken = [&](const QString& name) {
        for (const auto& v : plot_views_)
            if (v.title == name)
                return true;
        return false;
    };
    while (taken(t))
        t = base + QStringLiteral(" %1").arg(seq++);

    // 面板：仅折线图区（标题与 ✕ 同放在自绘 dock 标题栏的一行里）
    QWidget* panel = new QWidget;
    QVBoxLayout* p = new QVBoxLayout(panel);
    p->setContentsMargins(2, 2, 2, 2);
    p->setSpacing(2);

    PlotChart* chart = new PlotChart(panel);
    p->addWidget(chart, 1);

    // 创建可浮动/停靠面板（仿图像窗口）
    QDockWidget* dock = new QDockWidget(t, this);
    dock->setObjectName(QStringLiteral("plot_") + t);
    dock->setWidget(panel);
    dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea |
                          Qt::TopDockWidgetArea | Qt::BottomDockWidgetArea);
    dock->setFeatures(QDockWidget::DockWidgetMovable |
                      QDockWidget::DockWidgetFloatable);
    dock->resize(420, 300);

    // 自绘标题栏：标题文字与右上角 ✕ 同一行，替代原生双行布局。
    QWidget* tb = new QWidget(dock);
    tb->setObjectName(QStringLiteral("plotTitle"));
    tb->setStyleSheet(QStringLiteral(
        "QWidget#plotTitle { background-color:#f8f9fa; color:#2b2f33;"
        " border-bottom:1px solid #d0d4d8; font-weight:normal; }"));
    QHBoxLayout* th = new QHBoxLayout(tb);
    th->setContentsMargins(10, 1, 4, 1);
    th->setSpacing(4);
    QLabel* tlabel = new QLabel(t, tb);
    tlabel->setStyleSheet(QStringLiteral("background:transparent;"));
    QPushButton* close_btn = new QPushButton(QStringLiteral("✕"), tb);
    close_btn->setToolTip(QStringLiteral("关闭 Plot 窗口"));
    close_btn->setFixedSize(22, 22);
    th->addWidget(tlabel);
    th->addStretch(1);
    th->addWidget(close_btn);
    dock->setTitleBarWidget(tb);

    // 默认停靠位置与图像窗口一致（左下角 Displays 下方）
    if (displays_dock_) {
        if (!last_image_dock_ && !last_plot_dock_) {
            // 首个面板：与 Displays 垂直分栏并列
            addDockWidget(Qt::LeftDockWidgetArea, dock);
            splitDockWidget(displays_dock_, dock, Qt::Vertical);
        } else {
            // 已有面板：参照"添加第二个图像窗口"与其垂直并列；
            // 面板总数超过 2 个后合并为标签页。
            QDockWidget* prev = last_plot_dock_ ? last_plot_dock_
                                                : last_image_dock_;
            if ((int)(image_views_.size() + plot_views_.size()) <= 2)
                splitDockWidget(prev, dock, Qt::Vertical);
            else
                tabifyDockWidget(prev, dock);
        }
    }
    last_plot_dock_ = dock;

    plot_views_.push_back({panel, dock, chart, t});
    connect(close_btn, &QPushButton::clicked, this,
            [this, t]() { close_plot_view(t); });
}

void Visualize::close_plot_view(const QString& title)
{
    for (auto it = plot_views_.begin(); it != plot_views_.end(); ++it) {
        if (it->title != title)
            continue;
        if (last_plot_dock_ == it->dock)
            last_plot_dock_ = nullptr;
        delete it->dock;   // QDockWidget 持有 panel（含 chart），一并释放
        plot_views_.erase(it);
        return;
    }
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

// ==========================================================================
// Color Transformer 子行：PointCloud2 Display 行自带一个下拉，选择该话题
// 点云在右侧 3D 视图中的着色方式（FlatColor / AxisColor / Intensity / RGB8）。
// 幂等：已有该下拉则只对齐当前选择（switch_topic 后刷新绑定）；无则新建。
// 取值写入 rows_（互斥锁保护），flush 周期渲染时按新着色方式即时重绘。
// ==========================================================================
void Visualize::ensure_color_row(QTreeWidgetItem* item)
{
    // 幂等：为 PointCloud2 行补齐四个渲染属性子行（每个 = 属性名标签 + 编辑控件）
    //   1. Color Transformer  着色方式下拉
    //   2. Size (Pixels)      点大小（像素）
    //   3. Size (m)           点大小（米，>0 时按相机距离换算像素）
    //   4. Color              FlatColor 纯色模式可选颜色（取色器）
    // 已存在时仅同步当前值到控件；控件值变更会写回 rows_（互斥锁保护），
    // 下一轮 flush 按新设置立即重绘，无需等待新帧。
    if (!item)
        return;
    const QString topic = item->data(0, Qt::UserRole).toString();

    // 读取当前话题行渲染参数：锁内拷贝出基础类型值（跨线程缓冲的 rows_
    // 可能被后台回调同时写，绝不返回裸指针在锁外读取）。
    struct RenderParams {
        std::string mode;
        int px = 2;
        double m = 0.0;
        float r = 0.85f, g = 0.62f, b = 0.20f;   // FlatColor 纯色
    };
    const auto row_params = [&]() -> RenderParams {
        RenderParams rp;
        std::lock_guard<std::mutex> lk(mtx_);
        auto it = rows_.find(topic.toStdString());
        if (it != rows_.end()) {
            rp.mode = it->second.color_transformer;
            rp.px   = it->second.size_pixels;
            rp.m    = it->second.size_m;
            rp.r    = it->second.color_r;
            rp.g    = it->second.color_g;
            rp.b    = it->second.color_b;
        }
        return rp;
    };
    // 按钮底色 = 当前颜色、文字用对比色的样式助手（无捕获，可安全拷贝进信号）
    const auto style_btn = [](QPushButton* b, float r, float g, float bl) {
        const QColor c(qRound(r * 255.0f), qRound(g * 255.0f), qRound(bl * 255.0f));
        b->setText(QStringLiteral("点击选择颜色（当前 %1）").arg(c.name()));
        b->setStyleSheet(QStringLiteral(
            "QPushButton { background-color: %1; color: %2;"
            " border: 1px solid #666; border-radius: 3px; padding: 2px 6px; }")
            .arg(c.name())
            .arg(c.lightness() > 128 ? QStringLiteral("#000")
                                     : QStringLiteral("#fff")));
    };

    // Color Transformer 顺序表：下拉项 = 模式名 + 中文含义（label），
    // 存储值只用模式名（value），避免用选项文本做精确匹配。
    static const char* kModes[]  = {"FlatColor", "AxisColor", "Intensity", "RGB8"};
    static const char* kLabels[] = {
        "FlatColor（纯色）",
        "AxisColor（按坐标轴方向）",
        "Intensity（按强度灰度）",
        "RGB8（点云自带颜色）"};
    const auto mode_index = [&](const std::string& m) -> int {
        for (int k = 0; k < 4; ++k)
            if (m == kModes[k])
                return k;
        return -1;
    };

    // 已有子行扫描：收集三类编辑控件并同步当前值（未建的先留待下方补建）。
    // 每次 flush 调用都会执行，只同步不重复创建。
    QComboBox* cb = nullptr;
    QSpinBox* spx = nullptr;
    QDoubleSpinBox* sm = nullptr;
    QPushButton* cbtn = nullptr;
    for (int i = 0; i < item->childCount(); ++i) {
        QWidget* w = tree_->itemWidget(item->child(i), 0);
        if (!w)
            continue;
        if (!cb)
            cb  = w->findChild<QComboBox*>(QStringLiteral("ColorTransformerCombo"));
        if (!spx)
            spx = w->findChild<QSpinBox*>(QStringLiteral("PointSizePxSpin"));
        if (!sm)
            sm  = w->findChild<QDoubleSpinBox*>(QStringLiteral("PointSizeMSpin"));
        if (!cbtn)
            cbtn = w->findChild<QPushButton*>(QStringLiteral("FlatColorBtn"));
    }
    if (cb) {
        const int idx = mode_index(row_params().mode);
        if (idx >= 0)
            cb->setCurrentIndex(idx);
    }
    if (spx) {
        const int v = row_params().px;
        if (spx->value() != v)
            spx->setValue(v);
    }
    if (sm) {
        const double v = row_params().m;
        if (std::abs(sm->value() - v) > 1e-9)
            sm->setValue(v);
    }
    if (cbtn) {
        const RenderParams rp = row_params();
        style_btn(cbtn, rp.r, rp.g, rp.b);
    }
    if (cb && spx && sm && cbtn)
        return;   // 四个属性子行都已就位

    // 辅助：追加"属性名标签 + 编辑控件"横跨整行的子行
    const auto append_property_row = [&](const QString& label, const QString& tooltip,
                                         QWidget* editor) {
        QTreeWidgetItem* row = new QTreeWidgetItem(item);
        row->setFlags(row->flags() & ~Qt::ItemIsEditable);
        row->setFirstColumnSpanned(true);
        QWidget* wrap = new QWidget(tree_);
        auto* lay = new QHBoxLayout(wrap);
        lay->setContentsMargins(6, 1, 6, 1);
        lay->setSpacing(6);
        QLabel* lab = new QLabel(label, wrap);
        lab->setToolTip(tooltip);
        lay->addWidget(lab);
        lay->addWidget(editor, 1);
        tree_->setItemWidget(row, 0, wrap);
    };

    // ---- Color Transformer（缺失时补建）----
    if (!cb) {
        QComboBox* ncb = new QComboBox(tree_);
        ncb->setObjectName(QStringLiteral("ColorTransformerCombo"));
        for (int k = 0; k < 4; ++k)
            ncb->addItem(QString::fromUtf8(kLabels[k]));   // 每项自带中文含义
        append_property_row(
            QStringLiteral("Color Transformer"),
            QStringLiteral("点云着色方式（Color Transformer）：选择用于渲染点云的颜色模式。\n"
                           "FlatColor  单一纯色（暖橙，可在下方 Color 选项自定义）\n"
                           "AxisColor  按坐标轴方向着色\n"
                           "Intensity  按强度值归一化灰度\n"
                           "RGB8       使用点云自带的颜色"),
            ncb);
        connect(ncb, &QComboBox::activated, this, [this, item](int index) {
            QComboBox* box = qobject_cast<QComboBox*>(sender());
            if (!box)
                return;
            const QString t = item->data(0, Qt::UserRole).toString();
            std::lock_guard<std::mutex> lk(mtx_);
            auto it = rows_.find(t.toStdString());
            if (it != rows_.end() && index >= 0 && index < 4)
                it->second.color_transformer = kModes[index];   // 存模式名，不存显示文案
        });
        const int idx = mode_index(row_params().mode);
        if (idx >= 0)
            ncb->setCurrentIndex(idx);
    }

    // ---- Size (Pixels)：vtk 点精灵大小（像素）----
    if (!spx) {
        QSpinBox* nspx = new QSpinBox(tree_);
        nspx->setObjectName(QStringLiteral("PointSizePxSpin"));
        nspx->setRange(1, 32);
        nspx->setValue(row_params().px);
        nspx->setSuffix(QStringLiteral(" px"));
        append_property_row(
            QStringLiteral("Size (Pixels)"),
            QStringLiteral("点渲染大小（像素）：点精灵在屏幕上的直径。\n"
                           "范围 1~32，默认 2。若下方 Size (m) 大于 0 则以米为准。"),
            nspx);
        connect(nspx, qOverload<int>(&QSpinBox::valueChanged), this,
                [this, item](int v) {
                    const QString t = item->data(0, Qt::UserRole).toString();
                    std::lock_guard<std::mutex> lk(mtx_);
                    auto it = rows_.find(t.toStdString());
                    if (it != rows_.end())
                        it->second.size_pixels = v;
                });
    }

    // ---- Size (m)：以米为单位的点直径，>0 时按当前相机距离换算为像素 ----
    if (!sm) {
        QDoubleSpinBox* nsm = new QDoubleSpinBox(tree_);
        nsm->setObjectName(QStringLiteral("PointSizeMSpin"));
        nsm->setRange(0.0, 10.0);
        nsm->setSingleStep(0.01);
        nsm->setDecimals(3);
        nsm->setValue(row_params().m);
        nsm->setSuffix(QStringLiteral(" m"));
        append_property_row(
            QStringLiteral("Size (m)"),
            QStringLiteral("以米描述的点直径：>0 时按当前相机距离换算为像素\n"
                           "（数值越大点越大），0 表示禁用、改用 Size (Pixels)。"),
            nsm);
        connect(nsm, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
                [this, item](double v) {
                    const QString t = item->data(0, Qt::UserRole).toString();
                    std::lock_guard<std::mutex> lk(mtx_);
                    auto it = rows_.find(t.toStdString());
                    if (it != rows_.end())
                        it->second.size_m = v;
                });
    }

    // ---- Color：FlatColor 纯色模式使用的颜色（点击弹出取色器）----
    if (!cbtn) {
        QPushButton* nbtn = new QPushButton(tree_);
        nbtn->setObjectName(QStringLiteral("FlatColorBtn"));
        append_property_row(
            QStringLiteral("Color"),
            QStringLiteral("FlatColor 纯色模式使用的颜色（AxisColor / Intensity / RGB8\n"
                           "模式不受影响）。点击弹出取色器，选择后立即重绘。"),
            nbtn);
        const RenderParams rp = row_params();
        style_btn(nbtn, rp.r, rp.g, rp.b);
        connect(nbtn, &QPushButton::clicked, this,
                [this, item, style_btn]() {
                    const QString t = item->data(0, Qt::UserRole).toString();
                    // 取当前颜色作为取色器初始值（锁内拷贝）
                    float init[3] = {0.85f, 0.62f, 0.20f};
                    {
                        std::lock_guard<std::mutex> lk(mtx_);
                        auto it = rows_.find(t.toStdString());
                        if (it != rows_.end()) {
                            init[0] = it->second.color_r;
                            init[1] = it->second.color_g;
                            init[2] = it->second.color_b;
                        }
                    }
                    const QColor c = QColorDialog::getColor(
                        QColor(qRound(init[0] * 255.0f), qRound(init[1] * 255.0f),
                               qRound(init[2] * 255.0f)),
                        this, QStringLiteral("选择点云颜色（FlatColor 纯色）"));
                    if (!c.isValid())
                        return;   // 用户取消
                    const float r = (float)c.redF(), g = (float)c.greenF(),
                                  b = (float)c.blueF();
                    {
                        std::lock_guard<std::mutex> lk(mtx_);
                        auto it = rows_.find(t.toStdString());
                        if (it != rows_.end()) {
                            it->second.color_r = r;
                            it->second.color_g = g;
                            it->second.color_b = b;
                        }
                    }
                    if (QPushButton* btn = qobject_cast<QPushButton*>(sender()))
                        style_btn(btn, r, g, b);
                    flush();   // 立即按新颜色重绘，不必等定时器
                });
    }
}

// ==========================================================================
// Imu 详情子行：sensor_msgs/Imu 的 Display 行展开后显示实时数值
// （四元数 / 角速度 / 线性加速度），文本每帧由 flush 传入刷新。
// 幂等：已有该 QLabel（objectName "ImuDetailLabel"）则仅更新文本，
// 不重复创建子行。
// ==========================================================================
void Visualize::ensure_imu_row(QTreeWidgetItem* item,
                       const QString& orient, const QString& ang, const QString& acc)
{
    // 幂等：按 objectName 直接匹配 itemWidget 自身（每个子行的 widget 就是
    // 该 QLabel，不能再 findChild 查自身）；三个都在则仅刷新文本。
    QLabel* l_ori = nullptr;
    QLabel* l_ang = nullptr;
    QLabel* l_acc = nullptr;
    for (int i = 0; i < item->childCount(); ++i) {
        QWidget* w = tree_->itemWidget(item->child(i), 0);
        if (!w)
            continue;
        if (w->objectName() == QLatin1String("ImuOriLabel"))
            l_ori = qobject_cast<QLabel*>(w);
        else if (w->objectName() == QLatin1String("ImuAngLabel"))
            l_ang = qobject_cast<QLabel*>(w);
        else if (w->objectName() == QLatin1String("ImuAccLabel"))
            l_acc = qobject_cast<QLabel*>(w);
    }
    const auto set_text = [](QLabel* l, const QString& t) {
        if (l && l->text() != t)
            l->setText(t);
    };
    set_text(l_ori, orient);
    set_text(l_ang, ang);
    set_text(l_acc, acc);
    if (l_ori && l_ang && l_acc)
        return;   // 三个子行都已就位

    // 补齐缺失子行：可拖拽字段标签（按住左键拖入 Plot 折线图绘图，
    // 仿 PlotJuggler：拖动 angular velocity / linear acceleration 即在
    // 图中新增 x / y / z 三条曲线，orientation 新增 x / y / z / w 四条）。
    // 字段名 = 该 Display 行绑定的话题 + 字段组。
    const QString topic = item->data(0, Qt::UserRole).toString();
    const auto append = [&](const char* obj, const char* group, const QString& text) {
        QTreeWidgetItem* row = new QTreeWidgetItem(item);
        row->setFlags(row->flags() & ~Qt::ItemIsEditable);
        row->setFirstColumnSpanned(true);
        PlotFieldDragLabel* lab =
            new PlotFieldDragLabel(topic, QLatin1String(group), text, tree_);
        lab->setObjectName(QLatin1String(obj));
        lab->setToolTip(QStringLiteral(
            "\u62d6\u62fd\u5230 Plot \u6298\u7ebf\u56fe\u7a97\u53e3\u5373\u53ef\u7ed8\u5236\u8be5\u5b57\u6bb5\u66f2\u7ebf\uff08\u4eff PlotJuggler\uff09\n"
            "\u62d6\u52a8\u540e\u6bcf\u4e2a\u5206\u91cf\u81ea\u52a8\u4e3a\u4e00\u6761\u66f2\u7ebf\uff0c\u4f8b\u5982 angular velocity \u4ea7\u751f x / y / z"));
        tree_->setItemWidget(row, 0, lab);
    };
    if (!l_ori) append("ImuOriLabel", "orientation", orient);
    if (!l_ang) append("ImuAngLabel", "angular_velocity", ang);
    if (!l_acc) append("ImuAccLabel", "linear_acceleration", acc);
}
QComboBox* Visualize::combo_of(QTreeWidgetItem* item) const

{
    if (!item)
        return nullptr;
    for (int i = 0; i < item->childCount(); ++i) {
        QTreeWidgetItem* ch = item->child(i);
        QWidget* w = tree_->itemWidget(ch, 0);
        if (QComboBox* cb = qobject_cast<QComboBox*>(w))
            if (cb->objectName() != QStringLiteral("ColorTransformerCombo"))
                return cb;   // 只认话题选择下拉，跳过 Color Transformer 下拉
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
    if (keep) {
        keep->cancelled.store(true);   // 用户主动断开：停止自动重连
        keep->sub.disconnect();
    }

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
    // 旧话题的 Plot 曲线一并移除（切走后不再有采样流入）
    for (auto& pv : plot_views_)
        if (pv.chart)
            pv.chart->removeFieldTopic(old_topic);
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
    Subscription* subp = sub.get();   // 回调仅用裸指针，避免 shared_ptr 循环引用

    std::thread([this, sub, subp, t]() {
        bag_player::Subscriber& S = sub->sub;
        // 原始回调接口：先拿 net_message，按 data_type 自动识别类型再解码。
        // 回调同时检查 cancelled：用户在等待连接/播放期间移除话题时，
        // 下一帧到达即返回 false 终止派发，配合 wait() 让循环尽早退出。
        auto cb = [this, subp, &S](const bag_player::net_message& raw) -> bool {
            if (subp->cancelled.load())
                return false;   // 用户已移除/切换话题：停止本次数据流
            Visualize* v = g_vis.load(std::memory_order_relaxed);
            if (!v)
                return false;   // 窗口已关闭：停止回调
            dispatch_raw(v, S, raw);
            return true;
        };

        // 自动重连循环：发布端单轮播放结束（收到 END 帧 / 发布端退出 /
        // 主动断开）后并不退出，而是重新进入"等待发布端"状态——subscribe()
        // 内部在没有发布端时会无限重试扫描端口，因此再次 play 时自动恢复
        // 数据流，无需从界面手动移除话题再重新添加。
        // 仅在用户移除/切换话题（cancelled）或窗口关闭（g_vis=nullptr）
        // 时才结束循环。
        bool first_subscribe = true;   // 首轮订阅无需清理（无旧数据）
        for (;;) {
            if (sub->cancelled.load() ||
                !g_vis.load(std::memory_order_relaxed))
                break;
            const bool ok = S.subscribe(t, cb);
            if (!ok || sub->cancelled.load())
                break;

            // 重连时清理：重新播放时间戳从 0 开始，若不清除，上一轮的 Plot
            // 曲线样本会与新数据叠加。以 qApp 为接收人避免窗口关闭后悬垂。
            const bool relinked = !first_subscribe;
            first_subscribe = false;
            const std::string tt = t;
            QMetaObject::invokeMethod(qApp, [relinked, tt]() {
                Visualize* v = g_vis.load(std::memory_order_relaxed);
                if (!v)
                    return;
                if (relinked)
                    v->clear_plot_topic(QString::fromStdString(tt));
            }, Qt::QueuedConnection);

            // 阻塞等待本次数据流结束（收到 END 帧 / 发布端退出 / 主动断开）
            S.wait();
        }
    }).detach();

    // 后台线程持有 shared_ptr 副本，因此本句之后即便立即 Remove
    // 也不会在订阅过程中释放 Subscriber。
    subs_.push_back(std::move(sub));
}

// 新一轮播放开始时称为后台调用：清除该话题在 Plot 中的旧样本。
// 重新播放同一 bag 时时间戳会从 0 重新计时，若不清理
// 上一轮的曲线会与新数据在同一时间范围叠加显示。
void Visualize::clear_plot_topic(const QString& topic)
{
    {
        std::lock_guard<std::mutex> lk(mtx_);
        const auto it = plot_sample_pending_.find(topic.toStdString());
        if (it != plot_sample_pending_.end()) {
            it->second.clear();
            plot_sample_pending_.erase(it);
        }
    }
    for (auto& pv : plot_views_)
        if (pv.chart)
            pv.chart->clearTopicData(topic);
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
    if (keep) {
        keep->cancelled.store(true);   // 用户主动断开：停止自动重连
        keep->sub.disconnect();
    }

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

    // 该话题的 Plot 曲线一并移除（已取消订阅，不再有新采样）
    for (auto& pv : plot_views_)
        if (pv.chart)
            pv.chart->removeFieldTopic(topic);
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

    // 图像窗口：仅帧显示区。话题名 / 浮窗化按钮 / 关闭按钮统一放在
    // QDockWidget 的单层自绘标题栏里（setTitleBarWidget），不再两层。
    QWidget* panel = new QWidget;
    panel->setProperty("image_topic", QVariant(topic));
    QVBoxLayout* p = new QVBoxLayout(panel);
    p->setContentsMargins(1, 1, 1, 1);
    p->setSpacing(0);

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

    // 创建浮动/可停靠面板：允许拖到四边嵌入或脱出浮动。
    QDockWidget* dock = new QDockWidget(topic, this);
    dock->setObjectName(QStringLiteral("img_") + topic);
    dock->setWidget(panel);
    dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea |
                          Qt::TopDockWidgetArea | Qt::BottomDockWidgetArea);
    dock->setFeatures(QDockWidget::DockWidgetMovable |
                      QDockWidget::DockWidgetFloatable);
    dock->resize(420, 320);

    // 单层自绘标题栏：话题名 + 浮窗化按钮 + ✕ 关闭按钮，同一行。
    QWidget* tb = new QWidget(dock);
    tb->setObjectName(QStringLiteral("imgTitle"));
    tb->setStyleSheet(QStringLiteral(
        "QWidget#imgTitle { background-color:#f8f9fa; color:#2b2f33;"
        " border-bottom:1px solid #d0d4d8; font-weight:normal; }"));
    QHBoxLayout* th = new QHBoxLayout(tb);
    th->setContentsMargins(10, 1, 4, 1);
    th->setSpacing(4);
    QLabel* tlabel = new QLabel(topic, tb);
    tlabel->setStyleSheet(QStringLiteral("background:transparent;"));
    QPushButton* float_btn = new QPushButton(QStringLiteral("\u2b22"), tb);
    float_btn->setToolTip(QStringLiteral("浮窗化 / 停靠窗口"));
    float_btn->setFixedSize(22, 22);
    QPushButton* close_btn = new QPushButton(QStringLiteral("✕"), tb);
    close_btn->setToolTip(QStringLiteral("关闭图像窗口并移除该订阅"));
    close_btn->setFixedSize(22, 22);
    th->addWidget(tlabel);
    th->addStretch(1);
    th->addWidget(float_btn);
    th->addWidget(close_btn);
    dock->setTitleBarWidget(tb);
    // 浮窗按钮：点击在"浮动独立窗口 / 停靠回主窗口"间切换；图标随状态更新
    auto update_float_btn = [float_btn](bool floating) {
        float_btn->setText(floating ? QStringLiteral("\u2b21")
                                    : QStringLiteral("\u2b22"));
        float_btn->setToolTip(floating ? QStringLiteral("停靠回主窗口")
                                       : QStringLiteral("浮窗化为独立窗口"));
    };
    connect(float_btn, &QPushButton::clicked, this, [dock, update_float_btn]() {
        const bool f = !dock->isFloating();
        dock->setFloating(f);
        update_float_btn(f);
    });
    connect(dock, &QDockWidget::topLevelChanged, this,
            [update_float_btn](bool top) { update_float_btn(top); });
    v.dock = dock;
    v.title_label = tlabel;

    // 默认布局（仿 rviz）：左侧 Displays 信息列表，其下方（同列，左下角）
    // 叠加停靠图像面板，不占用中央 3D 视图。第一个图像与 Displays 垂直分栏
    // 并列；第二个再与第一个垂直分栏（两图同屏、可调占比）；第三个起与
    // 最近一个合为标签页。任一面板都可拖动到上/下/左/右或脱出浮动。
    if (!displays_dock_)
        return;
    // 与 add_plot 完全对称的面板布局：只有 Plot 与 Image 面板都不存在时才
    // 算"首个面板"（与 Displays 垂直分栏并列）；否则参照最近一个面板垂直
    // 并列（面板总数 <=2），更多时合为标签页。避免 Image 误判"首个"导致
    // 与现有 Plot 面板的布局冲突（信息栏被挤掉、新面板不可见）。
    if (!last_image_dock_ && !last_plot_dock_) {
        addDockWidget(Qt::LeftDockWidgetArea, dock);
        splitDockWidget(displays_dock_, dock, Qt::Vertical);
    } else if ((int)(image_views_.size() + plot_views_.size()) <= 2) {
        splitDockWidget(last_image_dock_ ? last_image_dock_ : last_plot_dock_,
                        dock, Qt::Vertical);
    } else {
        tabifyDockWidget(last_image_dock_ ? last_image_dock_ : last_plot_dock_,
                         dock);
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
    if (v.title_label)
        v.title_label->setText(new_topic);   // 单层标题栏同步显示新话题
    if (v.dock)
        v.dock->setWindowTitle(new_topic);   // 浮动窗口标题同步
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

void Visualize::on_imu(const QString& topic,
                       double ox, double oy, double oz, double ow,
                       double ax, double ay, double az,
                       double lx, double ly, double lz,
                       uint64_t sec, uint64_t nsec)
{
    const std::string t = topic.toStdString();
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = rows_.find(t);
    if (it != rows_.end()) {
        // 展开详情子行内容：四元数 / 角速度 / 线性加速度 各占一行（每帧刷新）
        char buf[128];
        std::snprintf(buf, sizeof(buf),
                      "orientation      ( %.4f, %.4f, %.4f, %.4f )",
                      ox, oy, oz, ow);
        it->second.imu_orient = buf;
        std::snprintf(buf, sizeof(buf),
                      "angular velocity ( %.4f, %.4f, %.4f )  rad/s",
                      ax, ay, az);
        it->second.imu_ang = buf;
        std::snprintf(buf, sizeof(buf),
                      "linear acc       ( %.4f, %.4f, %.4f )  m/s^2",
                      lx, ly, lz);
        it->second.imu_acc = buf;
        it->second.last_info = "imu";
    }

    // Plot 折线图采样缓冲：把 10 个分量按 (话题, 字段) 压入时间序列。
    // 只做纯数据追加（不触碰 Qt 对象），由主线程 flush 取走喂给曲线；
    // 单字段缓冲有上限，即使没有 Plot 窗口也不会无限增长。
    const double stamp = (double)sec + (double)nsec * 1e-9;
    auto& fields = plot_sample_pending_[t];
    const auto push = [&fields, stamp](const char* name, double v) {
        auto& q = fields[name];
        if (q.size() >= kPlotFieldCap)   // 丢弃最旧一半
            q.erase(q.begin(), q.begin() + (ptrdiff_t)(q.size() / 2));
        q.emplace_back(stamp, v);
    };
    push("orientation.x",         ox);
    push("orientation.y",         oy);
    push("orientation.z",         oz);
    push("orientation.w",         ow);
    push("angular_velocity.x",    ax);
    push("angular_velocity.y",    ay);
    push("angular_velocity.z",    az);
    push("linear_acceleration.x", lx);
    push("linear_acceleration.y", ly);
    push("linear_acceleration.z", lz);
}
void Visualize::on_pointcloud(const QString& topic, const std::vector<float>& xyz,
                              const std::vector<float>& intensity,
                              const std::vector<uint32_t>& rgba,
                              size_t max_points)
{
    std::lock_guard<std::mutex> lk(mtx_);
    auto it = rows_.find(topic.toStdString());
    if (it == rows_.end())
        return;   // 话题已移除：残留回调不再改写 3D 缓冲

    // 每个话题写入自己独立的缓冲（cloud_pending_[topic]），不同话题的
    // 帧互不覆盖。这是双点云话题不再交替全屏闪烁的关键一步。
    PendingCloud& pc = cloud_pending_[topic.toStdString()];

    const size_t np   = std::min(xyz.size() / 3, max_points);
    const size_t take = np * 3;
    pc.xyz.assign(xyz.begin(), xyz.begin() + (ptrdiff_t)take);
    const size_t ni = std::min(intensity.size(), np);
    pc.intensity.assign(intensity.begin(), intensity.begin() + (ptrdiff_t)ni);
    const size_t nr = std::min(rgba.size(), np);
    pc.rgba.assign(rgba.begin(), rgba.begin() + (ptrdiff_t)nr);
    pc.transformer = it->second.color_transformer;   // 随该话题下拉同步（列出后取最新快照也可）
    pc.dirty = true;
    it->second.last_info = "points " + std::to_string(take / 3);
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
        std::string imu_orient;     // Imu 四元数 (x,y,z,w)
        std::string imu_ang;        // Imu 角速度 (x,y,z) rad/s
        std::string imu_acc;        // Imu 线性加速度 (x,y,z) m/s^2
        std::string transformer;    // Color Transformer 着色方式
        int size_pixels = 2;        // Size (Pixels)
        double size_m = 0.0;        // Size (m)
        float color_r = 0.85f;      // FlatColor 纯色
        float color_g = 0.62f;
        float color_b = 0.20f;
    };
    std::vector<RowSnap> snap;
    std::vector<std::pair<std::string, ImageFrame>> frames;
    std::vector<ThreeDView::CloudFrame> cframes;
    std::vector<std::string> cloud_alive;   // 当前仍订阅的点云话题（几何组存活集）
    std::map<std::pair<std::string, std::string>,
             std::vector<std::pair<double, double>>> plot_new;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        snap.reserve(rows_.size());
        for (const auto& kv : rows_)
            snap.push_back({QString::fromStdString(kv.first), kv.second.item,
                            kv.second.count, kv.second.data_type,
                            kv.second.last_info, kv.second.imu_orient,
                            kv.second.imu_ang, kv.second.imu_acc,
                            kv.second.color_transformer,
                            kv.second.size_pixels, kv.second.size_m,
                            kv.second.color_r, kv.second.color_g, kv.second.color_b});
        for (auto& kv : image_pending_)
            if (kv.second.valid) {
                frames.emplace_back(kv.first, kv.second);
                kv.second.valid = false;   // 只取最新一帧，旧帧丢弃
            }
        // 存活集：当前仍有点云行的话题。其余话题的残留帧/几何组会被丢弃/移除。
        for (const auto& kv : rows_)
            if (kv.second.data_type == "sensor_msgs/PointCloud2")
                cloud_alive.push_back(kv.first);
        const std::set<std::string> alive_set(cloud_alive.begin(), cloud_alive.end());
        // 移出各话题新到帧：每话题独立缓冲,互不覆盖；
        // 已不在订阅集内的残留帧直接丢弃（switch_topic 后旧话题停更）。
        for (auto& kv : cloud_pending_) {
            if (!kv.second.dirty)
                continue;
            kv.second.dirty = false;
            if (!alive_set.count(kv.first)) {
                kv.second.xyz.clear();
                kv.second.intensity.clear();
                kv.second.rgba.clear();
                continue;
            }
            ThreeDView::CloudFrame f;
            f.topic = kv.first;
            f.xyz.swap(kv.second.xyz);
            f.intensity.swap(kv.second.intensity);
            f.rgba.swap(kv.second.rgba);
            f.transformer = kv.second.transformer;
            cframes.push_back(std::move(f));
        }

        // 取走 Plot 采样缓存：各 (topic, field) 槽位的新样本一次性搬出，
        // 交给各 Plot 曲线；没有曲线接收的字段自然丢弃（缓冲上限已防膨胀）
        for (auto& tk : plot_sample_pending_)
            for (auto& fk : tk.second)
                if (!fk.second.empty()) {
                    plot_new.emplace(std::make_pair(tk.first, fk.first),
                                     std::move(fk.second));
                    fk.second.clear();
                }
    }

    // 喂给所有 Plot 窗口的曲线（窗口已关闭时 chart 为 nullptr，自动跳过）
    if (!plot_new.empty())
        for (auto& pv : plot_views_)
            if (pv.chart)
                pv.chart->feed(plot_new);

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
        // 识别为 PointCloud2 话题后确保有 Color Transformer 着色下拉（幂等）
        if (r.data_type == "sensor_msgs/PointCloud2")
            ensure_color_row(r.item);
        // 识别为 Imu 话题后确保有三个数值子行（幂等；实时刷新数值）
        if (r.data_type == "sensor_msgs/Imu")
            ensure_imu_row(r.item,
                           QString::fromStdString(r.imu_orient),
                           QString::fromStdString(r.imu_ang),
                           QString::fromStdString(r.imu_acc));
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

    // 更新 3D 视图：逐话题叠加渲染。每个话题最近一帧 + 该行最新设置
    // （Color Transformer / Size / Color 变更后，下一轮 flush 即时生效）。
    for (auto& f : cframes) {
        const QString src = QString::fromStdString(f.topic);
        for (const auto& r : snap)
            if (r.topic == src) {
                f.transformer = r.transformer;
                f.size_pixels = r.size_pixels;
                f.size_m = r.size_m;
                f.color_r = r.color_r;
                f.color_g = r.color_g;
                f.color_b = r.color_b;
                break;
            }
    }
    if (view3d_)
        view3d_->set_clouds(std::move(cframes), cloud_alive);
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
    // QOpenGLWidget dock 拉出成独立顶层窗口(浮动)时，需要跨顶层窗口
    // 共享 OpenGL 上下文才能继续渲染；必须在 QApplication 创建前设置。
    QApplication::setAttribute(Qt::AA_ShareOpenGLContexts);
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