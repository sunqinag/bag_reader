// bag_reader (发布端) - 解析 bag 文件并通过 TCP 流式发布数据。
//
// 职责：解析 bag 文件（文件头 / chunk / 连接索引 / 消息索引），
// 监听 TCP 端口；play 子命令立即开始按时间线（实时节流）把每条消息
// 以原始字节帧发给已连接的订阅端。不等待订阅端连入——订阅端可随时
// 连接（播放过程中连入的连接只接收其连入之后的后续消息）。
// 本程序不负责反序列化（那是 bag_subscriber 订阅端的工作），
// 仅打印每条消息的元信息（时间戳 / topic / 类型 / 字节数）。
//
// Usage:
//   bag_reader play [options] <ros1.bag>   播放 bag（子命令 play 才会播放）
//   bag_reader info <ros1.bag>             仅打印 bag 元信息
//   bag_reader help                        显示帮助
//
// 子命令与选项均为无前缀单词；选项仅对 play 有效。
// 不带 play/info/help 子命令时输出帮助信息并退出（默认不播放）。
// Options:
//   rate <x>      播放倍速（默认 1.0）
//   start <sec>   跳过开头多少秒再播放
//   no-wait       尽可能快地迭代，不等待真实时间
//   loop          播完后从头循环播放（Ctrl-C 结束）
//   topic <name>  只发布指定话题（可多次指定；如 sensor_msgs/PointCloud2 话题）
//
// 端口号由发布端自动选择（从 11411 开始寻找空闲端口），无需人为指定。

#include "player.hpp"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace
{

static void print_usage(const char* prog)
{
    fprintf(stderr,
            "Usage: %s play [options] <ros1.bag>\n"
            "       %s info <ros1.bag>\n"
            "       %s help\n"
            "Publisher: parse a ROS1 bag and stream messages to subscribers over TCP.\n"
            "Commands and options are plain words (no dashes).\n"
            "Commands:\n"
            "  play           play the bag and stream messages to subscribers\n"
            "  info           print bag metadata (all topics, connections) and exit\n"
            "  help           show this help and exit\n"
            "Options (for play):\n"
            "  rate <x>       playback speed multiplier (default 1.0, e.g. 2 = 2x speed)\n"
            "  start <sec>    skip this many seconds into the bag before playing\n"
            "  no-wait        iterate as fast as possible (no real-time pacing)\n"
            "  loop           loop playback: restart from the beginning when done\n"
            "  topic <name>   play only this topic (repeatable; e.g. a PointCloud2 topic)\n",
            prog, prog, prog);
}

} // namespace

int main(int argc, char** argv)
{
    // ---- 播放配置：保存在 Options 中供发布端读取 ----
    bag_player::Publisher::Options opts;
    std::string cmd;          // 子命令：play / info / help
    std::string bag_file;     // bag 文件路径（位置参数）

    // ---- 命令行参数解析：子命令与选项均为无前缀单词 ----
    // 例：bag_reader play rate 2 start 5 no-wait /path/to.bag
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "rate" && i + 1 < argc) {
            opts.rate = std::atof(argv[++i]);
            if (opts.rate <= 0.0)
                opts.rate = 1.0;
        } else if (a == "start" && i + 1 < argc) {
            opts.start_offset = std::atof(argv[++i]);
        } else if (a == "topic" && i + 1 < argc) {
            opts.topics.push_back(argv[++i]); // 只发布该话题，可重复出现
        } else if (a == "no-wait") {
            opts.no_wait = true;
        } else if (a == "loop") {
            opts.loop = true;
        } else if (a == "help") {
            print_usage(argv[0]);
            return EXIT_SUCCESS;
        } else if (cmd.empty() && (a == "play" || a == "info")) {
            cmd = a;
        } else if (!a.empty() && a[0] == '-') {
            // 旧式 --xxx 选项：新语法已去掉前缀，给出友好提示；
            // 若后面跟着数字参数（如 --rate 2），一并跳过该值。
            fprintf(stderr,
                    "warning: '%s' looks like a dash-style option; use plain words "
                    "instead (e.g. 'rate 2' not '--rate 2')\n",
                    a.c_str());
            if (i + 1 < argc && argv[i + 1][0] != '-' &&
                (a == "--rate" || a == "--start")) {
                // 跳过旧的选项值，避免被当成 bag 路径
                ++i;
            }
        } else if (bag_file.empty()) {
            // 非子命令/选项单词：视为 bag 文件路径；若此时还没有子命令，
            // 视为误用（如旧式直接跟 bag 路径），交给下方校验打印帮助。
            bag_file = a;
        } else {
            fprintf(stderr, "warning: ignoring unexpected argument '%s'\n", a.c_str());
        }
    }

    // 必须带 play / info 子命令才能执行；带 help 时已在上方返回。
    // 仅输入 bag_reader（或仅给 bag 路径）时打印帮助。
    if (cmd == "help") {
        print_usage(argv[0]);
        return EXIT_SUCCESS;
    }
    if (bag_file.empty() || (cmd != "play" && cmd != "info")) {
        print_usage(argv[0]);
        return EXIT_FAILURE;
    }

    // ---- 发布端：配置并打开 bag ----
    bag_player::Publisher pub;
    pub.set_options(opts);

    if (!pub.open(bag_file)) {
        fprintf(stderr, "error: failed to open bag file '%s'\n", bag_file.c_str());
        return EXIT_FAILURE;
    }

    // 打印文件级元信息（大小 / 时间范围 / 桩总消息数 / connection / topic）
    pub.print_metadata();

    // 话题过滤提示（点云话题亦可直接过滤，不做类型区分地转发原始字节）
    if (!opts.topics.empty()) {
        printf("topic filter  :");
        for (size_t i = 0; i < opts.topics.size(); ++i)
            printf(" %s", opts.topics[i].c_str());
        printf("\n");
    }

    // info 子命令到此结束：只展示信息，不进入回放
    if (cmd == "info")
        return EXIT_SUCCESS;

    // ---- 启动 TCP 监听：端口由发布端自动选择（无需人为指定）----
    if (!pub.listen()) {
        fprintf(stderr, "error: failed to listen on any auto-allocated port\n");
        return EXIT_FAILURE;
    }
    printf("listening     : tcp://0.0.0.0:%u\n", (unsigned)pub.port());

    // 接受订阅端连接但不阻塞等待：立即返回（若已有订阅端等在连接队列中则马上
    // 握手）。随后 play() 立即开始处理数据并推进进度；播放期间新连入的订阅端
    // 会被持续接受（见 Publisher::play），自其连入时刻起开始发布后续消息。
    if (pub.accept_clients(0, 0) < 0) {
        fprintf(stderr, "error: failed to accept subscribers\n");
        return EXIT_FAILURE;
    }
    printf("subscribers   : %d connected (may connect any time)\n\n", pub.client_count());
    fflush(stdout);

    printf("== playback ==\n");
    if (opts.no_wait)
        printf("(no real-time pacing -- --no-wait set)\n");

    // ---- 立即开始处理数据（不等待订阅端）；检测到订阅端连接后向其发布 ----
    const long delivered = pub.play();

    // ---- 回放结束 ----
    printf("\npublished     : %ld messages\n", delivered);

    return EXIT_SUCCESS;
}