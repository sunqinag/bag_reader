#ifndef PLAYER_H
#define PLAYER_H

// bag_reader：仿照 rosbag play / subscribe 模型拆分的发布端与订阅端。
//
//   发布端 Publisher
//     职责：解析 bag 文件（文件级元信息、连接表），打开 TCP 监听端口；
//     客户端（订阅端）连接并声明要订阅的 topic 后，发布端按时间线
//     （实时节流）把每条消息以原始字节帧的形式流式发送给客户端，
//     结束后发送 FRAME_END 帧。订阅端完全不接触 bag 文件。
//
//   订阅端 Subscriber
//     职责：通过 TCP 连接发布端，报出自己需要的 topic 列表；接收
//     连接表（topic -> datatype + message_definition）和消息帧，
//     负责全部反序列化工作——把二进制 payload 解码成 JSON 文本
//     （dump_json），或提取传感器图像字节（extract_image）。
//     本类完全不使用 bag_rdr（也不链接 bag_rdr.cpp），只依赖网络帧内容。
//
// 协议（自定义、无状态小端字节流）：
//   帧 = [u32 magic][u8 kind][u32 len][payload]
//     kind 1 FRAME_SUBSCRIBE   client -> server：u32 count + 若干 u32 len/topic
//     kind 2 FRAME_CONNECTION  server -> client：连接表（topic/datatype/msg_def）
//     kind 3 FRAME_MESSAGE     server -> client：u64 secs, u64 nsecs, topic, data
//     kind 4 FRAME_END         server -> client：播放结束
//
// 图像默认只给出原始字节；同时提供 image->cv::Mat 的转换函数
// to_cv_mat()（依赖 OpenCV core/imgproc 头文件），供订阅端直接可视化。

#include "bag_rdr.hpp"

#include <arpa/inet.h>
#include <errno.h>
#include <signal.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>

// Image -> cv::Mat 转换依赖 OpenCV core/imgproc。
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

// PointCloud2 -> PCL 点云转换（sensor_msgs/PointCloud2 -> pcl::PointCloud）。
// PCL 为可选依赖：由 CMake find_package(PCL) 决定是否定义 BAG_PLAYER_HAVE_PCL；
// 未启用时跳过 PCL 相关代码，不影响其余功能。
#ifdef BAG_PLAYER_HAVE_PCL
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace bag_player
{

// ==========================================================================
// 消息定义解析基础设施（字段描述 / 二进制读取器 / 解码节点 / 类型查找），
// 由订阅端 Subscriber 使用。
// ==========================================================================
struct ros_field
{
    std::string type;
    std::string name;
    bool is_array = false;
    bool is_fixed_array = false;
    int fixed_len = 0;
};

struct msg_def
{
    std::string name;
    std::vector<ros_field> fields;
};

using defs_map = std::map<std::string, msg_def>;

struct bin_reader
{
    const char* p;
    size_t n;
    size_t off = 0;
    bool ok = true;

    bin_reader(const char* data, size_t size) : p(data), n(size) {}

    size_t remaining() const { return n - off; }

    bool skip(size_t k)
    {
        if (off + k > n) { ok = false; return false; }
        off += k;
        return true;
    }

    bool read_raw(const char** out, size_t k)
    {
        if (off + k > n) { ok = false; return false; }
        *out = p + off;
        off += k;
        return true;
    }

    bool read_u8(uint8_t& v)  { if (!skip(1)) return false; v = (uint8_t)p[off - 1];              return true; }
    bool read_i8(int8_t& v)   { if (!skip(1)) return false; v = (int8_t)p[off - 1];               return true; }
    bool read_u16(uint16_t& v)
    {
        if (!skip(2)) return false;
        const uint8_t* b = (const uint8_t*)(p + off - 2);
        v = (uint16_t)b[0] | (uint16_t)(b[1] << 8);
        return true;
    }
    bool read_i16(int16_t& v) { uint16_t u; if (!read_u16(u)) return false; v = (int16_t)u; return true; }
    bool read_u32(uint32_t& v)
    {
        if (!skip(4)) return false;
        const uint8_t* b = (const uint8_t*)(p + off - 4);
        v = (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
            ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
        return true;
    }
    bool read_i32(int32_t& v) { uint32_t u; if (!read_u32(u)) return false; v = (int32_t)u; return true; }
    bool read_u64(uint64_t& v)
    {
        if (!skip(8)) return false;
        const uint8_t* b = (const uint8_t*)(p + off - 8);
        v = 0;
        for (int i = 0; i < 8; ++i)
            v |= (uint64_t)b[i] << (8 * i);
        return true;
    }
    bool read_i64(int64_t& v) { uint64_t u; if (!read_u64(u)) return false; v = (int64_t)u; return true; }
    bool read_f32(float& v)   { uint32_t u; if (!read_u32(u)) return false; std::memcpy(&v, &u, 4); return true; }
    bool read_f64(double& v)  { uint64_t u; if (!read_u64(u)) return false; std::memcpy(&v, &u, 8); return true; }
};

struct value_node
{
    enum kind_t { NUL, NUM, FLAG, STRING, TIMEV, BYTES, ARRAY, OBJECT } kind = NUL;
    double num = 0;
    bool flag = false;
    int64_t isec = 0, insec = 0;
    std::string str;                             // STRING text / BYTES raw data
    long skipped = 0;                            // ARRAY: elements elided
    std::vector<value_node> arr;
    std::vector<std::pair<std::string, value_node>> obj;
};

static bool is_primitive(const std::string& t)
{
    return t == "bool" || t == "byte" || t == "char" || t == "int8" ||
           t == "uint8" || t == "int16" || t == "uint16" || t == "int32" ||
           t == "uint32" || t == "int64" || t == "uint64" || t == "float32" ||
           t == "float64" || t == "string" || t == "time" || t == "duration";
}

static size_t primitive_size(const std::string& t)
{
    if (t == "bool" || t == "byte" || t == "int8" || t == "uint8" || t == "char")
        return 1;
    if (t == "int16" || t == "uint16")
        return 2;
    if (t == "int32" || t == "uint32" || t == "float32")
        return 4;
    return 8;   // int64/uint64/float64/time/duration
}

// ROS allows the special short type name "Header" for std_msgs/Header, and
// some bags emit dependency types by short name. When the exact lookup
// fails, fall back to std_msgs/Header or a unique short-name (last path
// component) match.
static const msg_def* find_def(const defs_map& defs, const std::string& name)
{
    auto it = defs.find(name);
    if (it != defs.end())
        return &it->second;

    if (name == "Header") {
        auto hit = defs.find("std_msgs/Header");
        if (hit != defs.end())
            return &hit->second;
    }

    const msg_def* found = nullptr;
    for (const auto& kv : defs) {
        std::string::size_type pos = kv.first.find_last_of('/');
        std::string short_name = (pos == std::string::npos) ? kv.first : kv.first.substr(pos + 1);
        if (short_name == name) {
            if (found)      // ambiguous -> give up
                return nullptr;
            found = &kv.second;
        }
    }
    return found;
}

// Skip one field value (scalar / string / array / nested struct).
static void skip_value(bin_reader& r, const defs_map& defs, const ros_field& f)
{
    if (!r.ok)
        return;

    if (!f.is_array) {
        if (f.type == "string") {
            uint32_t len;
            if (!r.read_u32(len)) { r.ok = false; return; }
            r.skip(len);
        } else if (f.type == "time" || f.type == "duration") {
            r.skip(8);
        } else if (is_primitive(f.type)) {
            r.skip(primitive_size(f.type));
        } else {
            const msg_def* sub = find_def(defs, f.type);
            if (!sub) { r.ok = false; return; }
            for (const auto& subf : sub->fields)
                skip_value(r, defs, subf);
        }
        return;
    }

    uint32_t count = 0;
    if (f.is_fixed_array) {
        count = (uint32_t)f.fixed_len;
    } else {
        uint32_t c;
        if (!r.read_u32(c)) { r.ok = false; return; }
        count = c;
    }
    if (count > r.remaining()) { r.ok = false; return; }

    if (f.type == "string") {
        for (uint32_t i = 0; i < count; ++i) {
            uint32_t len;
            if (!r.read_u32(len)) { r.ok = false; return; }
            if (!r.skip(len)) return;
        }
        return;
    }
    if (is_primitive(f.type)) {
        r.skip((size_t)count * primitive_size(f.type));
        return;
    }
    const msg_def* sub = find_def(defs, f.type);
    if (!sub) { r.ok = false; return; }
    for (uint32_t i = 0; i < count; ++i)
        for (const auto& subf : sub->fields)
            skip_value(r, defs, subf);
}

// ---- msg definition parsing ----------------------------------------------
static void split_msg_parts(const std::string& text, std::vector<std::string>& parts)
{
    std::string cur;
    size_t n = text.size();
    size_t i = 0;
    while (i < n) {
        size_t j = text.find('\n', i);
        if (j == std::string::npos)
            j = n;
        std::string line = text.substr(i, j - i);
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        bool is_sep = line.size() >= 10
                   && line.find_first_not_of('=') == std::string::npos;
        if (is_sep) {
            if (!cur.empty()) {
                parts.push_back(cur);
                cur.clear();
            }
        } else {
            cur += line;
            cur += '\n';
        }
        i = j + 1;
    }
    if (!cur.empty())
        parts.push_back(cur);
}

static void parse_msg_part(const std::string& part, msg_def& md)
{
    size_t n = part.size();
    size_t i = 0;
    while (i < n) {
        size_t j = part.find('\n', i);
        if (j == std::string::npos)
            j = n;
        std::string line = part.substr(i, j - i);
        i = j + 1;

        size_t hash = line.find('#');
        if (hash != std::string::npos)
            line = line.substr(0, hash);
        size_t b = line.find_first_not_of(" \t\r");
        if (b == std::string::npos)
            continue;
        size_t e = line.find_last_not_of(" \t\r");
        line = line.substr(b, e - b + 1);
        if (line.empty())
            continue;

        size_t ws = line.find_first_of(" \t");
        std::string type_spec = (ws == std::string::npos) ? line : line.substr(0, ws);
        std::string rest      = (ws == std::string::npos) ? ""   : line.substr(ws);
        size_t nb = rest.find_first_not_of(" \t");
        std::string name = (nb == std::string::npos) ? "" : rest.substr(nb);

        if (name.empty() || name.find('=') != std::string::npos)
            continue;

        ros_field f;
        size_t br = type_spec.find('[');
        if (br != std::string::npos) {
            if (type_spec.back() != ']')
                continue;
            f.is_array = true;
            std::string cnt = type_spec.substr(br + 1, type_spec.size() - br - 2);
            f.is_fixed_array = !cnt.empty();
            if (f.is_fixed_array)
                f.fixed_len = (int)strtol(cnt.c_str(), nullptr, 10);
            f.type = type_spec.substr(0, br);
        } else {
            f.type = type_spec;
        }
        f.name = name;
        md.fields.push_back(f);
    }
}

static void parse_all_definitions(const std::string& text,
                                  const std::string& top_name,
                                  defs_map& defs)
{
    std::vector<std::string> parts;
    split_msg_parts(text, parts);
    for (size_t pid = 0; pid < parts.size(); ++pid) {
        std::string part      = parts[pid];
        std::string part_name = (pid == 0) ? top_name : "";
        if (part.compare(0, 5, "MSG: ") == 0) {
            size_t nl = part.find('\n');
            part_name = part.substr(5, (nl == std::string::npos) ? std::string::npos : nl - 5);
            part      = (nl == std::string::npos) ? std::string() : part.substr(nl + 1);
        }
        if (part_name.empty())
            continue;
        msg_def md;
        md.name = part_name;
        parse_msg_part(part, md);
        defs[part_name] = md;
    }
}

// ---- decoding helpers -----------------------------------------------------
static void json_escape_print(const char* data, size_t len)
{
    putchar('"');
    for (size_t i = 0; i < len; ++i) {
        unsigned char c = (unsigned char)data[i];
        switch (c) {
            case '"':  fputs("\\\"", stdout); break;
            case '\\': fputs("\\\\", stdout); break;
            case '\n': fputs("\\n", stdout);  break;
            case '\r': fputs("\\r", stdout);  break;
            case '\t': fputs("\\t", stdout);  break;
            default:
                if (c < 0x20)
                    printf("\\u%04x", (unsigned)c);
                else
                    putchar(c);
        }
    }
    putchar('"');
}

static void decode_scalar(bin_reader& r, const std::string& type, value_node& out)
{
    if (type == "bool") {
        uint8_t v; if (r.read_u8(v)) { out.kind = value_node::FLAG; out.flag = (v != 0); }
    } else if (type == "int8" || type == "byte") {
        int8_t v; if (r.read_i8(v)) { out.kind = value_node::NUM; out.num = (double)(int)v; }
    } else if (type == "char" || type == "uint8") {
        uint8_t v; if (r.read_u8(v)) { out.kind = value_node::NUM; out.num = (double)(unsigned)v; }
    } else if (type == "int16") {
        int16_t v; if (r.read_i16(v)) { out.kind = value_node::NUM; out.num = v; }
    } else if (type == "uint16") {
        uint16_t v; if (r.read_u16(v)) { out.kind = value_node::NUM; out.num = v; }
    } else if (type == "int32") {
        int32_t v; if (r.read_i32(v)) { out.kind = value_node::NUM; out.num = v; }
    } else if (type == "uint32") {
        uint32_t v; if (r.read_u32(v)) { out.kind = value_node::NUM; out.num = v; }
    } else if (type == "int64") {
        int64_t v; if (r.read_i64(v)) { out.kind = value_node::NUM; out.num = (double)v; }
    } else if (type == "uint64") {
        uint64_t v; if (r.read_u64(v)) { out.kind = value_node::NUM; out.num = (double)v; }
    } else if (type == "float32") {
        float v; if (r.read_f32(v)) { out.kind = value_node::NUM; out.num = v; }
    } else if (type == "float64") {
        double v; if (r.read_f64(v)) { out.kind = value_node::NUM; out.num = v; }
    } else if (type == "string") {
        uint32_t len;
        if (!r.read_u32(len)) { r.ok = false; return; }
        if (len > r.remaining()) { r.ok = false; return; }
        const char* s;
        if (r.read_raw(&s, len)) {
            out.kind = value_node::STRING;
            out.str.assign(s, len);
        }
    } else if (type == "time" || type == "duration") {
        int32_t sec = 0, nsec = 0;
        r.read_i32(sec);
        r.read_i32(nsec);
        out.kind = value_node::TIMEV;
        out.isec = sec;
        out.insec = nsec;
    }
}

static void decode_struct(bin_reader& r, const defs_map& defs,
                          const std::string& type, value_node& out);

static void decode_value(bin_reader& r, const defs_map& defs,
                         const std::string& type, value_node& out)
{
    if (is_primitive(type))
        decode_scalar(r, type, out);
    else
        decode_struct(r, defs, type, out);
}

static void decode_field(bin_reader& r, const defs_map& defs,
                         const ros_field& f, value_node& out)
{
    if (!f.is_array) {
        decode_value(r, defs, f.type, out);
        return;
    }

    uint32_t count = 0;
    if (f.is_fixed_array) {
        count = (uint32_t)f.fixed_len;
    } else {
        uint32_t c;
        if (!r.read_u32(c)) { out.kind = value_node::NUL; return; }
        count = c;
    }
    if (count > r.remaining()) {
        if (r.ok)
            fprintf(stderr, "warning: array '%s[%u]' length exceeds remaining bytes\n",
                    f.name.c_str(), count);
        r.ok = false;
        out.kind = value_node::NUL;
        return;
    }
    if (count == 0) {
        out.kind = value_node::ARRAY;
        return;
    }

    if (f.type == "uint8" || f.type == "char" || f.type == "int8") {
        // byte array -> keep raw bytes for image payloads / hex preview
        const char* s;
        if (r.read_raw(&s, count)) {
            out.kind = value_node::BYTES;
            out.str.assign(s, count);
        }
        return;
    }

    const uint32_t max_elements = 1024;
    if (count > max_elements) {
        out.kind = value_node::ARRAY;
        out.skipped = count;
        // skip the payload so a later summary offset stays consistent
        if (is_primitive(f.type)) {
            for (uint32_t i = 0; i < count; ++i) {
                if (f.type == "string") {
                    uint32_t len;
                    if (!r.read_u32(len)) { r.ok = false; return; }
                    r.skip(len);
                } else if (f.type == "time" || f.type == "duration") {
                    r.skip(8);
                } else {
                    r.skip(primitive_size(f.type));
                }
                if (!r.ok) return;
            }
            return;
        } else {
            r.ok = false;
            return;
        }
    }

    out.kind = value_node::ARRAY;
    out.arr.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
        value_node elem;
        decode_value(r, defs, f.type, elem);
        out.arr.push_back(std::move(elem));
        if (!r.ok)
            break;
    }
}

static void decode_struct(bin_reader& r, const defs_map& defs,
                          const std::string& type, value_node& out)
{
    const msg_def* md = find_def(defs, type);
    if (!md || md->fields.empty()) {
        out.kind = value_node::OBJECT;
        value_node unk;
        unk.kind = value_node::STRING;
        unk.str = type;
        out.obj.push_back({"__unknown_type__", std::move(unk)});
        value_node und;
        und.kind = value_node::NUM;
        und.num = (double)r.remaining();
        out.obj.push_back({"__undecoded_bytes__", std::move(und)});
        r.ok = false;
        return;
    }
    out.kind = value_node::OBJECT;
    for (const auto& f : md->fields) {
        value_node field_node;
        decode_field(r, defs, f, field_node);
        if (!r.ok)
            break;
        out.obj.push_back({f.name, std::move(field_node)});
    }
}

static void print_node(const value_node& v)
{
    switch (v.kind) {
        case value_node::NUL:
            fputs("null", stdout);
            break;
        case value_node::NUM:
            printf("%.17g", (double)v.num);
            break;
        case value_node::FLAG:
            fputs(v.flag ? "true" : "false", stdout);
            break;
        case value_node::STRING:
            json_escape_print(v.str.data(), v.str.size());
            break;
        case value_node::TIMEV:
            printf("{\"sec\":%lld,\"nsec\":%lld}",
                   (long long)v.isec, (long long)v.insec);
            break;
        case value_node::BYTES: {
            fputs("\"0x", stdout);
            size_t shown = (v.str.size() < 64) ? v.str.size() : 64;
            for (size_t i = 0; i < shown; ++i)
                printf("%02x", (unsigned char)v.str[i]);
            if (v.str.size() > shown)
                fputs("...", stdout);
            printf("\" (%zu bytes)", v.str.size());
            break;
        }
        case value_node::ARRAY:
            if (v.skipped > 0) {
                printf("[.. %ld elements, skipped ..]", v.skipped);
                break;
            }
            putchar('[');
            for (size_t i = 0; i < v.arr.size(); ++i) {
                if (i)
                    fputs(", ", stdout);
                print_node(v.arr[i]);
            }
            putchar(']');
            break;
        case value_node::OBJECT:
            putchar('{');
            for (size_t i = 0; i < v.obj.size(); ++i) {
                if (i)
                    fputs(", ", stdout);
                json_escape_print(v.obj[i].first.data(), v.obj[i].first.size());
                fputs(": ", stdout);
                print_node(v.obj[i].second);
            }
            putchar('}');
            break;
    }
}

// ---- image field readers --------------------------------------------------
static void read_string_value(bin_reader& r, std::string& out)
{
    uint32_t len;
    if (!r.read_u32(len)) { r.ok = false; return; }
    if (len > r.remaining()) { r.ok = false; return; }
    const char* s;
    if (r.read_raw(&s, len))
        out.assign(s, len);
}

static void read_bytes_value(bin_reader& r, const ros_field& f, std::vector<char>& out)
{
    uint32_t count = 0;
    if (f.is_fixed_array) {
        count = (uint32_t)f.fixed_len;
    } else {
        uint32_t c;
        if (!r.read_u32(c)) { r.ok = false; return; }
        count = c;
    }
    if (count > r.remaining()) { r.ok = false; return; }
    const char* s;
    if (r.read_raw(&s, count))
        out.assign(s, s + count);
}

// ==========================================================================
// 网络传输层（小端字节流）
// ==========================================================================
static const uint32_t NET_MAGIC = 0x31474142;   // "BAG1" little-endian

// 自动端口发现：发布端从基准端口开始寻找可绑定的空闲端口，订阅端在
// 相同范围内逐端口探测并握手完成定位。两端共用同一组常量，无需人为指定。
static const uint16_t kDefaultPortBase = 11411;
static const int      kPortScanRange   = 64;

// 订阅端等待发布端时的重试间隔（毫秒）。找不到发布端就按此节奏持续探测，
// 配合 accept_clients() 的阻塞等待，实现发布/订阅双方互相等待。
static const int      kConnectRetryIntervalMs = 500;

// Subscriber 默认连接本机发布端；无需人为指定 host。
static const char     kDefaultHost[]   = "127.0.0.1";

enum net_frame_kind : uint8_t
{
    FRAME_SUBSCRIBE  = 1,   // client -> server
    FRAME_CONNECTION = 2,   // server -> client
    FRAME_MESSAGE    = 3,   // server -> client
    FRAME_END        = 4,   // server -> client
};

// 供 listen/connect 使用：忽略 SIGPIPE 使 write 失败通过返回码暴露。
static void ignore_sigpipe()
{
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = SIG_IGN;
    sigaction(SIGPIPE, &sa, nullptr);
}

static bool tcp_write_all(int fd, const void* data, size_t n)
{
    const char* p = (const char*)data;
    size_t sent = 0;
    while (sent < n) {
#ifdef MSG_NOSIGNAL
        ssize_t r = ::send(fd, p + sent, n - sent, MSG_NOSIGNAL);
#else
        ssize_t r = ::send(fd, p + sent, n - sent, 0);
#endif
        if (r < 0) {
            if (errno == EINTR)
                continue;
            return false;
        }
        if (r == 0)
            return false;
        sent += (size_t)r;
    }
    return true;
}

static bool tcp_read_all(int fd, void* data, size_t n)
{
    char* p = (char*)data;
    size_t got = 0;
    while (got < n) {
        ssize_t r = ::recv(fd, p + got, n - got, 0);
        if (r < 0) {
            if (errno == EINTR)
                continue;
            return false;
        }
        if (r == 0)
            return false;   // peer closed
        got += (size_t)r;
    }
    return true;
}

// ---- little-endian payload writers / readers ------------------------------
static void put_u32(std::string& out, uint32_t v)
{
    out.push_back((char)(v & 0xff));
    out.push_back((char)((v >> 8) & 0xff));
    out.push_back((char)((v >> 16) & 0xff));
    out.push_back((char)((v >> 24) & 0xff));
}

static void put_u64(std::string& out, uint64_t v)
{
    for (int i = 0; i < 8; ++i)
        out.push_back((char)((v >> (8 * i)) & 0xff));
}

static void put_str(std::string& out, const std::string& s)
{
    put_u32(out, (uint32_t)s.size());
    out += s;
}

static bool get_u32(const char* p, size_t n, size_t& off, uint32_t& v)
{
    if (off + 4 > n)
        return false;
    const uint8_t* b = (const uint8_t*)(p + off);
    v = (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
        ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    off += 4;
    return true;
}

static bool get_u64(const char* p, size_t n, size_t& off, uint64_t& v)
{
    if (off + 8 > n)
        return false;
    const uint8_t* b = (const uint8_t*)(p + off);
    v = 0;
    for (int i = 0; i < 8; ++i)
        v |= (uint64_t)b[i] << (8 * i);
    off += 8;
    return true;
}

static bool get_str(const char* p, size_t n, size_t& off, std::string& s)
{
    uint32_t len;
    if (!get_u32(p, n, off, len))
        return false;
    if (off + len > n)
        return false;
    s.assign(p + off, len);
    off += len;
    return true;
}

// ---- frame serialization --------------------------------------------------
static bool write_frame(int fd, uint8_t kind, const std::string& payload)
{
    char hdr[9];
    uint32_t magic = NET_MAGIC;
    uint32_t len = (uint32_t)payload.size();
    hdr[0] = (char)(magic & 0xff);
    hdr[1] = (char)((magic >> 8) & 0xff);
    hdr[2] = (char)((magic >> 16) & 0xff);
    hdr[3] = (char)((magic >> 24) & 0xff);
    hdr[4] = (char)kind;
    hdr[5] = (char)(len & 0xff);
    hdr[6] = (char)((len >> 8) & 0xff);
    hdr[7] = (char)((len >> 16) & 0xff);
    hdr[8] = (char)((len >> 24) & 0xff);
    if (!tcp_write_all(fd, hdr, 9))
        return false;
    if (!len)
        return true;
    return tcp_write_all(fd, payload.data(), payload.size());
}

static bool read_frame(int fd, uint8_t& kind, std::string& payload)
{
    char hdr[9];
    if (!tcp_read_all(fd, hdr, 9))
        return false;
    uint32_t magic = (uint32_t)(unsigned char)hdr[0] |
                     ((uint32_t)(unsigned char)hdr[1] << 8) |
                     ((uint32_t)(unsigned char)hdr[2] << 16) |
                     ((uint32_t)(unsigned char)hdr[3] << 24);
    if (magic != NET_MAGIC)
        return false;
    kind = (uint8_t)hdr[4];
    uint32_t len = (uint32_t)(unsigned char)hdr[5] |
                   ((uint32_t)(unsigned char)hdr[6] << 8) |
                   ((uint32_t)(unsigned char)hdr[7] << 16) |
                   ((uint32_t)(unsigned char)hdr[8] << 24);
    payload.clear();
    if (len) {
        payload.resize(len);
        if (!tcp_read_all(fd, &payload[0], len))
            return false;
    }
    return true;
}

// ==========================================================================
// 网络消息（订阅端回调载荷，不依赖 bag_rdr）
// ==========================================================================
struct net_message
{
    uint64_t sec = 0;       // ROS stamp seconds
    uint64_t nsec = 0;      // ROS stamp nanoseconds
    std::string topic;      // e.g. "/imu0"
    std::string data_type;  // e.g. "sensor_msgs/Imu"
    std::vector<char> data; // raw serialized payload
};

// ==========================================================================
// 具体消息类型（各 topic 对应的数据格式）。
// 从 net_message 二进制 payload 反序列化得到，订阅回调直接使用：
//   Imu           -> sensor_msgs/Imu           （/imu0）
//   Image         -> sensor_msgs/Image         （/cam0/image_raw、/cam1/image_raw）
//   PointStamped  -> geometry_msgs/PointStamped（/leica/position）
// 每个类型均继承 net_message，因此 sec/nsec/topic/data_type 等帧元信息
// 在回调中仍然直接可用。
// ==========================================================================
struct StdHeader                // std_msgs/Header
{
    uint32_t seq = 0;
    int32_t stamp_sec = 0;
    int32_t stamp_nsec = 0;
    std::string frame_id;
};

struct Imu : net_message         // sensor_msgs/Imu
{
    StdHeader header;
    double orientation_x = 0, orientation_y = 0, orientation_z = 0, orientation_w = 0;
    double angular_velocity_x = 0, angular_velocity_y = 0, angular_velocity_z = 0;
    double linear_acceleration_x = 0, linear_acceleration_y = 0, linear_acceleration_z = 0;
};

struct Image : net_message       // sensor_msgs/Image
{
    StdHeader header;
    uint32_t height = 0;
    uint32_t width = 0;
    std::string encoding;
    bool is_bigendian = false;
    uint32_t step = 0;
    std::vector<char> data;      // 像素字节
};

// sensor_msgs/Image -> OpenCV Mat。
// 逐通道解析像素布局，输出为可独立显示的 BGR（多通道）/ 灰度（单通道）图像；
// 返回的 cv::Mat 拥有独立数据（不引用 Image::data），可安全缓存。
// 未知/不支持的 encoding 返回空 Mat。
static inline cv::Mat to_cv_mat(const Image& msg)
{
    size_t channels = 0;
    int cv_type = CV_8UC1;
    if (msg.encoding == "mono8") {
        channels = 1;
        cv_type = CV_8UC1;
    } else if (msg.encoding == "mono16" || msg.encoding == "16UC1") {
        channels = 1;
        cv_type = CV_16UC1;
    } else if (msg.encoding == "rgb8" || msg.encoding == "bgr8") {
        channels = 3;
        cv_type = CV_8UC3;
    } else if (msg.encoding == "rgba8" || msg.encoding == "bgra8") {
        channels = 4;
        cv_type = CV_8UC4;
    } else if (msg.encoding == "yuv422" || msg.encoding == "yuv4:2:2") {
        channels = 2;
        cv_type = CV_8UC2;
    } else if (msg.encoding == "bayer_bggr8" || msg.encoding == "bayer_rggb8" ||
               msg.encoding == "bayer_gbrg8" || msg.encoding == "bayer_grbg8") {
        channels = 1;
        cv_type = CV_8UC1;
    } else {
        fprintf(stderr, "warning: unsupported image encoding '%s'\n",
                msg.encoding.c_str());
        return cv::Mat();
    }

    // 用零拷贝视图包装原始像素；随后 cvtColor / clone 使之成为独立数据。
    cv::Mat raw((int)msg.height, (int)msg.width, cv_type, (void*)msg.data.data(),
                (size_t)msg.step ? (size_t)msg.step : (size_t)msg.width * channels);

    cv::Mat out;
    if (msg.encoding == "rgb8")
        cv::cvtColor(raw, out, cv::COLOR_RGB2BGR);
    else if (msg.encoding == "bgr8")
        out = raw.clone();
    else if (msg.encoding == "rgba8")
        cv::cvtColor(raw, out, cv::COLOR_RGBA2BGRA);
    else if (msg.encoding == "bgra8")
        out = raw.clone();
    else if (msg.encoding == "yuv422" || msg.encoding == "yuv4:2:2")
        cv::cvtColor(raw, out, cv::COLOR_YUV2BGR_YUY2);
    else if (msg.encoding == "bayer_bggr8")
        cv::cvtColor(raw, out, cv::COLOR_BayerBG2BGR);
    else if (msg.encoding == "bayer_rggb8")
        cv::cvtColor(raw, out, cv::COLOR_BayerRG2BGR);
    else if (msg.encoding == "bayer_gbrg8")
        cv::cvtColor(raw, out, cv::COLOR_BayerGB2BGR);
    else if (msg.encoding == "bayer_grbg8")
        cv::cvtColor(raw, out, cv::COLOR_BayerGR2BGR);
    else
        out = raw.clone();   // mono8 / mono16 原样复制
    return out;
}

struct PointStamped : net_message // geometry_msgs/PointStamped
{
    StdHeader header;
    double point_x = 0, point_y = 0, point_z = 0;
};

// ==========================================================================
// 点云：字段描述 sensor_msgs/PointField 与消息体 sensor_msgs/PointCloud2。
// PointCloud2 的 data 为整片点数据的原始字节；单点字节数为 point_step，
// 每个字段按 PointField.offset 在单点内定位。
// ==========================================================================
struct PointField
{
    std::string name;    // 字段名：x / y / z / intensity / ring ...
    uint32_t offset = 0; // 字段相对单点起点的字节偏移
    uint8_t datatype = 0;// 1 INT8 / 2 UINT8 / 3 INT16 / 4 UINT16 /
                         // 5 INT32 / 6 UINT32 / 7 FLOAT32 / 8 FLOAT64
    uint32_t count = 1;  // 元素个数（一般为 1）
};

struct PointCloud2 : net_message       // sensor_msgs/PointCloud2
{
    StdHeader header;
    uint32_t height = 1; // 1 = 无序点云；>1 = 有序（行）
    uint32_t width = 0;  // 每行点数；无序时即总点数
    std::vector<PointField> fields;
    bool is_bigendian = false;
    uint32_t point_step = 0; // 单点字节数
    uint32_t row_step = 0;   // 单行字节数
    std::vector<char> data;  // 全部点数据
    bool is_dense = false;   // true 表示数据中无无效点（NaN/Inf）
};

#ifdef BAG_PLAYER_HAVE_PCL
// 从点云数据缓冲的指定字节偏移处解析一个数值（按 PointField.datatype 解释，
// 字节序由 is_bigendian 决定）。解析失败返回 false。
static inline bool parse_field_number(const std::vector<char>& data,
                                      size_t byte_off, uint8_t datatype,
                                      bool big_endian, double& out)
{
    size_t nbytes;
    switch (datatype) {
        case 1: case 2:             nbytes = 1; break; // INT8 / UINT8
        case 3: case 4:             nbytes = 2; break; // INT16 / UINT16
        case 5: case 6: case 7:     nbytes = 4; break; // INT32 / UINT32 / FLOAT32
        case 8:                     nbytes = 8; break; // FLOAT64
        default: return false;                          // 未知 datatype
    }
    if (byte_off + nbytes > data.size())
        return false;
    const uint8_t* b = (const uint8_t*)&data[byte_off];
    switch (datatype) {
        case 1:   // INT8
            out = (double)(int8_t)b[0];
            return true;
        case 2:   // UINT8
            out = (double)b[0];
            return true;
        case 3: { // INT16
            uint16_t v = big_endian ? (uint16_t)(((uint16_t)b[0] << 8) | b[1])
                                    : (uint16_t)(((uint16_t)b[1] << 8) | b[0]);
            out = (double)(int16_t)v;
            return true;
        }
        case 4: { // UINT16
            uint16_t v = big_endian ? (uint16_t)(((uint16_t)b[0] << 8) | b[1])
                                    : (uint16_t)(((uint16_t)b[1] << 8) | b[0]);
            out = (double)v;
            return true;
        }
        case 5: { // INT32
            uint32_t v = big_endian ? ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                                     ((uint32_t)b[2] << 8) | (uint32_t)b[3]
                                    : ((uint32_t)b[3] << 24) | ((uint32_t)b[2] << 16) |
                                     ((uint32_t)b[1] << 8) | (uint32_t)b[0];
            out = (double)(int32_t)v;
            return true;
        }
        case 6: { // UINT32
            uint32_t v = big_endian ? ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                                     ((uint32_t)b[2] << 8) | (uint32_t)b[3]
                                    : ((uint32_t)b[3] << 24) | ((uint32_t)b[2] << 16) |
                                     ((uint32_t)b[1] << 8) | (uint32_t)b[0];
            out = (double)v;
            return true;
        }
        case 7: { // FLOAT32
            uint32_t v = big_endian ? ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                                     ((uint32_t)b[2] << 8) | (uint32_t)b[3]
                                    : ((uint32_t)b[3] << 24) | ((uint32_t)b[2] << 16) |
                                     ((uint32_t)b[1] << 8) | (uint32_t)b[0];
            float f;
            std::memcpy(&f, &v, 4);
            out = (double)f;
            return true;
        }
        case 8: { // FLOAT64
            uint64_t v = 0;
            if (big_endian) {
                for (int i = 0; i < 8; ++i)
                    v = (v << 8) | b[i];
            } else {
                for (int i = 0; i < 8; ++i)
                    v |= (uint64_t)b[i] << (8 * i);
            }
            double d;
            std::memcpy(&d, &v, 8);
            out = d;
            return true;
        }
        default:
            return false;   // 未知 datatype
    }
}

// sensor_msgs/PointCloud2 -> PCL 点云（pcl::PointCloud<pcl::PointXYZ>）。
// 按 PointField 记录的 x / y / z 字节偏移逐点解析；字节序遵循 is_bigendian。
// 返回写入的点数；找不到 xyz 字段、数据不足或解析中断时返回 0。
// 未启用 PCL（BAG_PLAYER_HAVE_PCL 未定义）时该函数不存在。
static inline size_t to_pcl_cloud(const PointCloud2& msg,
                                  pcl::PointCloud<pcl::PointXYZ>& cloud)
{
    cloud.clear();
    if (msg.data.empty() || msg.point_step == 0)
        return 0;

    uint32_t off_x = 0, off_y = 0, off_z = 0;
    uint8_t  t_x = 0, t_y = 0, t_z = 0;
    bool has_x = false, has_y = false, has_z = false;
    for (size_t i = 0; i < msg.fields.size(); ++i) {
        const PointField& f = msg.fields[i];
        if (f.count == 0)
            continue;
        if (f.name == "x")      { off_x = f.offset; t_x = f.datatype; has_x = true; }
        else if (f.name == "y") { off_y = f.offset; t_y = f.datatype; has_y = true; }
        else if (f.name == "z") { off_z = f.offset; t_z = f.datatype; has_z = true; }
    }
    if (!(has_x && has_y && has_z)) {
        fprintf(stderr,
                "warning: point cloud on '%s' has no x/y/z fields\n",
                msg.topic.c_str());
        return 0;
    }

    const uint64_t n = (uint64_t)msg.height * (uint64_t)msg.width;
    if (msg.data.size() < (size_t)msg.point_step * (size_t)n)
        return 0;
    cloud.resize((size_t)n);
    size_t out = 0;  // 有效（有限数值）点数；跳过 NaN/Inf 无效点
    for (size_t i = 0; i < (size_t)n; ++i) {
        const size_t base = i * (size_t)msg.point_step;
        double vx, vy, vz;
        if (!parse_field_number(msg.data, base + off_x, t_x, msg.is_bigendian, vx) ||
            !parse_field_number(msg.data, base + off_y, t_y, msg.is_bigendian, vy) ||
            !parse_field_number(msg.data, base + off_z, t_z, msg.is_bigendian, vz)) {
            cloud.resize(out);
            return out;
        }
        const float fx = (float)vx, fy = (float)vy, fz = (float)vz;
        if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz))
            continue;   // NaN/Inf 无效点：跳过，PCL 无法渲染
        cloud.points[out].x = fx;
        cloud.points[out].y = fy;
        cloud.points[out].z = fz;
        ++out;
    }
    cloud.resize(out);
    return (size_t)out;
}
// 把 PointCloud2 按与 to_pcl_cloud 相同的字段/过滤规则解析为点云及其
// 着色辅助数据。返回有效点数；xyz 为交错 x,y,z；intensity/rgba 与有效点
// 一一对应（无对应字段时分别为 NaN / 0，长度仍与点数一致），
// 方便渲染端按索引直接取用。
static inline size_t to_pc_cols(const PointCloud2& msg,
                                std::vector<float>& xyz,
                                std::vector<float>& intensity,
                                std::vector<uint32_t>& rgba)
{
    xyz.clear(); intensity.clear(); rgba.clear();
    if (msg.data.empty() || msg.point_step == 0)
        return 0;

    uint32_t off_x=0, off_y=0, off_z=0, off_i=0, off_c=0;
    uint8_t  t_x=0,  t_y=0,  t_z=0,  t_i=0,  t_c=0;
    bool hx=false, hy=false, hz=false, hi=false, hc=false;
    for (size_t i = 0; i < msg.fields.size(); ++i) {
        const PointField& f = msg.fields[i];
        if (f.count == 0)
            continue;
        if      (f.name == "x") { off_x = f.offset; t_x = f.datatype; hx = true; }
        else if (f.name == "y") { off_y = f.offset; t_y = f.datatype; hy = true; }
        else if (f.name == "z") { off_z = f.offset; t_z = f.datatype; hz = true; }
        else if (f.name == "intensity") { off_i = f.offset; t_i = f.datatype; hi = true; }
        else if (f.name == "rgb" || f.name == "rgba") { off_c = f.offset; t_c = f.datatype; hc = true; }
    }
    if (!(hx && hy && hz))
        return 0;

    const uint64_t n = (uint64_t)msg.height * (uint64_t)msg.width;
    if (msg.data.size() < (size_t)msg.point_step * (size_t)n)
        return 0;
    const float fnan = std::numeric_limits<float>::quiet_NaN();
    xyz.reserve((size_t)n * 3); intensity.reserve((size_t)n); rgba.reserve((size_t)n);
    for (size_t i = 0; i < (size_t)n; ++i) {
        const size_t base = i * (size_t)msg.point_step;
        double vx, vy, vz;
        if (!parse_field_number(msg.data, base + off_x, t_x, msg.is_bigendian, vx) ||
            !parse_field_number(msg.data, base + off_y, t_y, msg.is_bigendian, vy) ||
            !parse_field_number(msg.data, base + off_z, t_z, msg.is_bigendian, vz))
            return xyz.size() / 3;
        const float fx = (float)vx, fy = (float)vy, fz = (float)vz;
        if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz))
            continue;   // NaN/Inf 无效点：跳过，保持与 to_pcl_cloud 一致
        xyz.push_back(fx); xyz.push_back(fy); xyz.push_back(fz);

        if (hi) {
            double vi;
            if (parse_field_number(msg.data, base + off_i, t_i,
                                   msg.is_bigendian, vi))
                intensity.push_back((float)vi);
            else
                intensity.push_back(fnan);
        } else {
            intensity.push_back(fnan);
        }

        if (hc) {
            // rgb/rgba 常见为 UINT32 打包（0x00RRGGBB）或 FLOAT32 位模式：
            // 直接取原始位模式还原颜色，避免经 double 丢失精度。
            uint32_t v = 0;
            if (t_c == 6 || t_c == 7) {
                const uint8_t* b = (const uint8_t*)&msg.data[base + off_c];
                if (msg.is_bigendian)
                    v = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                        ((uint32_t)b[2] << 8) | (uint32_t)b[3];
                else
                    v = ((uint32_t)b[3] << 24) | ((uint32_t)b[2] << 16) |
                        ((uint32_t)b[1] << 8) | (uint32_t)b[0];
            } else {
                double vd;
                if (parse_field_number(msg.data, base + off_c, t_c,
                                       msg.is_bigendian, vd))
                    v = (uint32_t)vd;
            }
            rgba.push_back(v);
        } else {
            rgba.push_back(0);
        }
    }
    return xyz.size() / 3;
}

#endif // BAG_PLAYER_HAVE_PCL

// ---- 具体消息类型的字段读取器（按 msg_def 逐字段匹配名字）---------------
static bool read_header(bin_reader& r, const defs_map& defs,
                        const ros_field& f, StdHeader& h)
{
    const msg_def* sub = find_def(defs, f.type);
    if (!sub) { r.ok = false; return false; }
    for (const auto& sf : sub->fields) {
        if (sf.name == "seq") {
            uint32_t v;
            if (!r.read_u32(v)) { r.ok = false; return false; }
            h.seq = v;
        } else if (sf.name == "stamp") {
            int32_t s = 0, ns = 0;
            if (!r.read_i32(s) || !r.read_i32(ns)) { r.ok = false; return false; }
            h.stamp_sec = s;
            h.stamp_nsec = ns;
        } else if (sf.name == "frame_id") {
            read_string_value(r, h.frame_id);
        } else {
            skip_value(r, defs, sf);
        }
        if (!r.ok)
            return false;
    }
    return true;
}

static bool read_quaternion(bin_reader& r, const defs_map& defs, const ros_field& f,
                            double& x, double& y, double& z, double& w)
{
    const msg_def* sub = find_def(defs, f.type);
    if (!sub) { r.ok = false; return false; }
    for (const auto& sf : sub->fields) {
        if (sf.name == "x")       r.read_f64(x);
        else if (sf.name == "y")  r.read_f64(y);
        else if (sf.name == "z")  r.read_f64(z);
        else if (sf.name == "w")  r.read_f64(w);
        else                      skip_value(r, defs, sf);
        if (!r.ok)
            return false;
    }
    return true;
}

static bool read_vector3(bin_reader& r, const defs_map& defs, const ros_field& f,
                         double& x, double& y, double& z)
{
    const msg_def* sub = find_def(defs, f.type);
    if (!sub) { r.ok = false; return false; }
    for (const auto& sf : sub->fields) {
        if (sf.name == "x")       r.read_f64(x);
        else if (sf.name == "y")  r.read_f64(y);
        else if (sf.name == "z")  r.read_f64(z);
        else                      skip_value(r, defs, sf);
        if (!r.ok)
            return false;
    }
    return true;
}

// 读取一个 sensor_msgs/PointField 字段描述（name / offset / datatype / count）。
static bool read_point_field(bin_reader& r, const defs_map& defs,
                             const ros_field& f, PointField& out)
{
    const msg_def* sub = find_def(defs, f.type);
    if (!sub) { r.ok = false; return false; }
    for (const auto& sf : sub->fields) {
        if (sf.name == "name") {
            read_string_value(r, out.name);
        } else if (sf.name == "offset") {
            uint32_t v;
            if (!r.read_u32(v)) { r.ok = false; break; }
            out.offset = v;
        } else if (sf.name == "datatype") {
            uint8_t v;
            if (!r.read_u8(v)) { r.ok = false; break; }
            out.datatype = v;
        } else if (sf.name == "count") {
            uint32_t v;
            if (!r.read_u32(v)) { r.ok = false; break; }
            out.count = v;
        } else {
            skip_value(r, defs, sf);
        }
        if (!r.ok)
            return false;
    }
    return true;
}

// ==========================================================================
class Publisher
{
public:
    struct Options
    {
        double rate = 1.0;          // playback speed multiplier
        double start_offset = 0.0;  // seconds to skip from the start
        bool no_wait = false;       // disable real-time pacing
        bool loop = false;          // loop playback: restart from the beginning when done
        std::vector<std::string> topics;  // optional publish-side filter
    };

    struct conn_entry
    {
        std::string topic;
        std::string datatype;
        std::string msg_def;
    };

    // 单个订阅端连接：独立 socket + 该客户端声明的订阅列表。
    struct client_conn
    {
        int fd = -1;
        std::vector<std::string> subscribed;
    };

    bool open(const std::string& path)
    {
        if (bag_.open(path.c_str())) {
            bag_path_ = path;
            load_connections();
            return true;
        }
        return false;
    }

    bool is_open() const { return !bag_path_.empty(); }

    const char* bag_path() const { return bag_path_.c_str(); }
    size_t file_size() const { return bag_.file_size(); }
    size_t total_messages() const { return bag_.size(); }
    double start_time() const { return bag_.start_timestamp().to_double(); }
    double end_time() const { return bag_.end_timestamp().to_double(); }

    const Options& options() const { return opts_; }
    void set_options(const Options& o) { opts_ = o; }

    const std::vector<conn_entry>& connections() const { return connections_; }

    void print_metadata()
    {
        printf("file       : %s\n", bag_path());
        printf("size       : %zu bytes\n", file_size());
        printf("time range : %.9f ~ %.9f s\n", start_time(), end_time());
        printf("bag total  : %zu messages\n\n", total_messages());

        bag_rdr::view view = bag_.get_view();
        printf("== connections ==\n");
        view.for_each_connection([](const bag_rdr::view::connection_data& c) {
            printf("  topic: %s\n"
                   "    type      : %s\n"
                   "    md5sum    : %s\n"
                   "    callerid  : %s\n"
                   "    latching  : %s\n",
                   c.topic.to_string().c_str(),
                   c.datatype.to_string().c_str(),
                   c.md5sum.to_string().c_str(),
                   c.callerid.to_string().c_str(),
                   c.latching ? "yes" : "no");
        });

        printf("\n== present topics ==\n");
        for (const auto& t : view.present_topics())
            printf("  %s\n", t.to_string().c_str());
    }

    // 自动端口发现：自基准端口起依次尝试监听，直到绑定成功。
    // 返回 true 后调用 accept_client() 等待订阅端，实际端口见 port()。
    bool listen()
    {
        ignore_sigpipe();
        for (int i = 0; i < kPortScanRange; ++i) {
            const uint16_t try_port = (uint16_t)(kDefaultPortBase + i);
            int fd = ::socket(AF_INET, SOCK_STREAM, 0);
            if (fd < 0) {
                perror("socket");
                return false;
            }
            int on = 1;
            setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));

            sockaddr_in addr;
            std::memset(&addr, 0, sizeof(addr));
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_ANY);
            addr.sin_port = htons(try_port);
            if (::bind(fd, (const sockaddr*)&addr, sizeof(addr)) < 0) {
                // 端口被占用，关闭后尝试下一个
                ::close(fd);
                continue;
            }
            if (::listen(fd, 4) < 0) {
                perror("listen");
                ::close(fd);
                return false;
            }
            listen_fd_ = fd;
            port_ = try_port;
            return true;
        }
        fprintf(stderr,
                "error: no free port in range %u..%u\n",
                (unsigned)kDefaultPortBase,
                (unsigned)(kDefaultPortBase + kPortScanRange) - 1u);
        return false;
    }

    uint16_t port() const { return port_; }
    bool has_listener() const { return listen_fd_ >= 0; }

    // 接受订阅端连接：
    //   first_timeout_ms   等待第一个订阅端连入的最长时间（毫秒）。
    //                       -1 = 无限等待（传统"先订阅后播放"模式）；
    //                       >=0 = 最多等这么久，等不到也立即返回，调用方可随即
    //                             开始播放（播放期间仍会继续接受新连入的订阅端）。
    //   settle_window_ms   首个连接之后、继续收集更多订阅端的空闲窗口（毫秒）。
    // 每接受一个订阅端都会立即下发其连接表。返回已接受的客户端数量；失败返回 -1。
    int accept_clients(int first_timeout_ms = -1, int settle_window_ms = 800)
    {
        if (listen_fd_ < 0)
            return -1;

        // 1) 等待第一个订阅端（first_timeout_ms < 0 时无限等待）
        if (accept_one_within(first_timeout_ms))
            send_connection_table_to(clients_.back());

        // 2) 空闲窗口内继续接受其余订阅端；每接受一个也立即下发连接表。
        while (accept_one_within(settle_window_ms))
            send_connection_table_to(clients_.back());
        return (int)clients_.size();
    }

    int client_count() const { return (int)clients_.size(); }

private:
    // 读取并解析一个客户端连接发来的 SUBSCRIBE 帧，存入 clients_。
    // 成功返回 true（连接归 clients_ 所有），失败返回 false（调用方负责 close）。
    bool add_client(int fd)
    {
        uint8_t kind = 0;
        std::string payload;
        if (!read_frame(fd, kind, payload) || kind != FRAME_SUBSCRIBE) {
            fprintf(stderr, "error: expected SUBSCRIBE frame from client\n");
            return false;
        }
        client_conn c;
        c.fd = fd;
        const char* p = payload.data();
        size_t off = 0;
        uint32_t ntopics = 0;
        if (!get_u32(p, payload.size(), off, ntopics))
            return false;
        for (uint32_t i = 0; i < ntopics; ++i) {
            std::string s;
            if (!get_str(p, payload.size(), off, s))
                return false;
            c.subscribed.push_back(s);
        }
        clients_.push_back(std::move(c));
        return true;
    }

    // 在 timeout_ms 空闲窗口内尝试接受一个新订阅端；无新连接返回 false。
    // timeout_ms < 0 表示无限等待（阻塞直到有连接）。
    bool accept_one_within(int timeout_ms)
    {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(listen_fd_, &rfds);
        struct timeval tv_storage;
        struct timeval* tv = nullptr;   // nullptr = 无限等待
        if (timeout_ms >= 0) {
            tv_storage.tv_sec = timeout_ms / 1000;
            tv_storage.tv_usec = (timeout_ms % 1000) * 1000;
            tv = &tv_storage;
        }
        int s = ::select(listen_fd_ + 1, &rfds, nullptr, nullptr, tv);
        if (s <= 0 || !FD_ISSET(listen_fd_, &rfds))
            return false;
        sockaddr_in cli;
        socklen_t clen = sizeof(cli);
        int fd = ::accept(listen_fd_, (sockaddr*)&cli, &clen);
        if (fd < 0)
            return false;
        printf("subscriber    : connected\n");
        fflush(stdout);
        if (!add_client(fd)) {
            ::close(fd);
            return false;
        }
        return true;
    }

public:

    // 向单个客户端发送连接表（topic/datatype/msg_def）。
    // 每个客户端只收到自己订阅过的 topic；空订阅（全部）则收全表。
    bool send_connection_table_to(const client_conn& c)
    {
        if (c.fd < 0)
            return false;
        std::string payload;
        std::vector<const conn_entry*> sel;
        for (const auto& e : connections_) {
            if (c.subscribed.empty() ||
                std::find(c.subscribed.begin(), c.subscribed.end(), e.topic) != c.subscribed.end())
                sel.push_back(&e);
        }
        put_u32(payload, (uint32_t)sel.size());
        for (const conn_entry* e : sel) {
            put_str(payload, e->topic);
            put_str(payload, e->datatype);
            put_str(payload, e->msg_def);
        }
        return write_frame(c.fd, FRAME_CONNECTION, payload);
    }

    // 向所有已连接的客户端发送连接表（topic/datatype/msg_def）。
    // 每个客户端只收到自己订阅过的 topic；空订阅（全部）则收全表。
    bool send_connection_tables()
    {
        bool ok = true;
        for (const auto& c : clients_) {
            if (c.fd < 0)
                continue;
            std::string payload;
            std::vector<conn_entry*> sel;
            for (auto& e : connections_) {
                if (c.subscribed.empty() ||
                    std::find(c.subscribed.begin(), c.subscribed.end(), e.topic) != c.subscribed.end())
                    sel.push_back(&e);
            }
            put_u32(payload, (uint32_t)sel.size());
            for (const conn_entry* e : sel) {
                put_str(payload, e->topic);
                put_str(payload, e->datatype);
                put_str(payload, e->msg_def);
            }
            if (!write_frame(c.fd, FRAME_CONNECTION, payload))
                ok = false;
        }
        return ok;
    }

    // 按时间线播放 bag 并向已连接客户端流式推送消息帧，结束后发送 END 帧。
    // 启动即进入数据处理并推进进度（不等待订阅端）；新连入的订阅端被随时接受，
    // 只接收其连入之后的后续消息（实时流式语义）。返回实际推送的消息条数。
    // loop 模式下播完后保持连接从头循环，直到进程被 Ctrl-C 终止。默认返回的是
    // 单轮推送条数；loop 模式直到结束后才会返回累计值。
    long play()
    {
        // 话题过滤每轮通用；起点时间（start_offset）按轮应用。
        bag_rdr::view base_view = bag_.get_view();
        if (!opts_.topics.empty())
            base_view.set_topics(opts_.topics);

        long sent_total = 0;      // 累计所有轮次实际推送的消息条数
        unsigned loop_i = 0;      // 当前轮次编号（从 0 起；仅 loop 模式自增）

        for (;;) {
            // 每轮重新生成视图并重设节流基准墙钟，保证时间线每次都从头对齐
            bag_rdr::view view = base_view;
            if (opts_.start_offset > 0.0) {
                double start = start_time() + opts_.start_offset;
                view.with_start_time(common::timestamp{start});
            }

            const double play_start = (opts_.start_offset > 0.0)
                ? start_time() + opts_.start_offset : start_time();
            const auto wall_start = std::chrono::steady_clock::now();

            // ---- 处理/播放进度基准：总时间跨度 / 结束时间 / 总消息数 ----
            const long total = (long)total_messages();
            const double total_span = std::max(end_time() - play_start, 1e-9);
            const double end_t = end_time();

            // ---- 启动状态提示：不等待订阅端，立即进入数据处理进度 ----
            int live0 = 0;
            for (auto& c : clients_)
                if (c.fd >= 0)
                    ++live0;
            const char* realtime_note = opts_.no_wait
                ? " (no-wait: no real-time pacing)" : "";
            printf(">> play     : t=[%.3f, %.3f] s, %ld msgs%s%s\n",
                   play_start, end_t, total, realtime_note,
                   loop_i > 0 ? " (looping)" : "");
            if (live0 > 0)
                printf(">> streaming: %d subscriber(s) connected - publishing to them now\n", live0);
            else
                printf(">> scanning : no subscriber yet - processing data; will publish once a subscriber connects\n");
            fflush(stdout);

            long sent = 0;          // 本轮已实际发布（推送给订阅端）的消息条数
            long processed = 0;     // 本轮已处理（数据进度）的消息条数
            auto last_accept_check = std::chrono::steady_clock::now();
            auto last_progress = std::chrono::steady_clock::now();

            for (const auto& msg : view) {
                // 接受新连入的订阅端并立即下发连接表；只有真实订阅者（非枚举用
                // 空订阅的临时连接）才打印发布提示。
                auto accept_any = [&]() {
                    if (accept_one_within(0)) {
                        send_connection_table_to(clients_.back());
                        if (!clients_.back().subscribed.empty()) {
                            printf("\n>> subscriber connected: publishing subsequent messages from t=%.3f s\n",
                                   msg.stamp.to_double());
                            fflush(stdout);
                        }
                    }
                };

                if (!opts_.no_wait) {
                    double target = (msg.stamp.to_double() - play_start) / opts_.rate;
                    // 实时节流切小片：长等待期间穿插接受新订阅端连接
                    // （GUI 的 Add 对话框枚举话题时以空订阅临时连入，稍后即断开）。
                    while (true) {
                        const double wall_now = std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - wall_start).count();
                        const double remain = target - wall_now;
                        if (remain <= 0.0)
                            break;
                        std::this_thread::sleep_for(std::chrono::duration<double>(
                            std::min(remain, 0.010)));
                        accept_any();
                    }
                }
                // 每条消息之间限频探测一次新连接（实时追帧/no_wait 消息极密时，
                // 上面的睡眠分片几乎不执行，这里保证仍能及时响应新连接）。
                const auto now = std::chrono::steady_clock::now();
                if (std::chrono::duration<double>(now - last_accept_check).count() >= 0.02) {
                    accept_any();
                    last_accept_check = now;
                }

                const std::string t = msg.topic().to_string();

                // 构造一次消息载荷，广播给订阅了该 topic 的所有客户端
                std::string payload;
                put_u64(payload, msg.stamp.secs);
                put_u64(payload, msg.stamp.nsecs);
                put_str(payload, t);
                std::string d(msg.message_data_block.data(), msg.message_data_block.size());
                put_str(payload, d);

                bool any_sent = false;
                for (size_t i = 0; i < clients_.size(); ++i) {
                    auto& c = clients_[i];
                    if (c.fd < 0)
                        continue;
                    // 客户端未订阅本 topic 则跳过（空订阅 = 全部）
                    if (!c.subscribed.empty() &&
                        std::find(c.subscribed.begin(), c.subscribed.end(), t) == c.subscribed.end())
                        continue;
                    if (write_frame(c.fd, FRAME_MESSAGE, payload)) {
                        any_sent = true;
                    } else {
                        ::close(c.fd);
                        c.fd = -1;   // 客户端断开：标记并从后续广播中略过
                    }
                }
                if (any_sent)
                    ++sent;
                ++processed;

                // ---- 数据进度：无论有无订阅端都在推进，限频 ~10Hz 覆盖同一行 ----
                const auto now2 = std::chrono::steady_clock::now();
                if (std::chrono::duration<double>(now2 - last_progress).count() >= 0.10) {
                    int live = 0;
                    for (const auto& c : clients_)
                        if (c.fd >= 0)
                            ++live;
                    const double pct = std::min(
                        (msg.stamp.to_double() - play_start) / total_span * 100.0, 100.0);
                    printf("\rt=%.3f / %.3f s  %6.2f%%  %ld / %ld msgs  delivered %ld  conn %d  ",
                           msg.stamp.to_double(), end_t, pct, processed, total, sent, live);
                    fflush(stdout);
                    last_progress = now2;
                }
            }

            // 结束：补最终状态并换行，避免与后续输出粘连
            int live_end = 0;
            for (const auto& c : clients_)
                if (c.fd >= 0)
                    ++live_end;
            printf("\rt=%.3f / %.3f s  100.00%%  %ld / %ld msgs  delivered %ld  conn %d\n",
                   end_t, end_t, total, total, sent, live_end);
            fflush(stdout);

            if (!opts_.loop) {
                for (auto& c : clients_) {
                    if (c.fd >= 0) {
                        write_frame(c.fd, FRAME_END, std::string());
                        ::close(c.fd);
                        c.fd = -1;
                    }
                }
                clients_.clear();
                return sent;
            }

            // 循环模式：保持已连接订阅端不断开，从头开始下一轮
            sent_total += sent;
            ++loop_i;
            printf("\n== loop %u: restarting playback from t=%.3f s ==\n\n",
                   loop_i, play_start);
            fflush(stdout);
        }
        return sent_total;
    }

    void close_listener()
    {
        for (auto& c : clients_) {
            if (c.fd >= 0) {
                ::close(c.fd);
                c.fd = -1;
            }
        }
        clients_.clear();
        if (listen_fd_ >= 0) {
            ::close(listen_fd_);
            listen_fd_ = -1;
        }
    }

private:
    void load_connections()
    {
        connections_.clear();
        bag_rdr::view view = bag_.get_view();
        view.for_each_connection([this](const bag_rdr::view::connection_data& c) {
            conn_entry e;
            e.topic = c.topic.to_string();
            e.datatype = c.datatype.to_string();
            e.msg_def = c.msg_def.to_string();
            connections_.push_back(e);
        });
    }

    bag_rdr bag_;
    std::string bag_path_;
    Options opts_;
    int listen_fd_ = -1;
    uint16_t port_ = 0;
    std::vector<client_conn> clients_;
    std::vector<conn_entry> connections_;
};

// ==========================================================================
// 订阅端 Subscriber：TCP 连接发布端，订阅指定 topic，反序列化回调。
// 本类完全不使用 bag_rdr 的 bag API，只处理网络帧内容。
// ==========================================================================
class Subscriber
{
public:
    struct Options
    {
        // 仅接收并处理白名单 topic；空列表表示接收全部。
        std::vector<std::string> topics;
    };

    struct image_payload
    {
        bool is_compressed = false;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t step = 0;
        bool is_bigendian = false;
        std::string encoding;   // sensor_msgs/Image only
        std::string format;     // sensor_msgs/CompressedImage only
        std::vector<char> data;
    };

    // 自动端口发现：从基准端口开始依次尝试握手，定位本机发布端。
    // 无需人为指定 host / 端口号。成功返回 true，实际端口见 port()。
    bool subscribe(const std::string& topic)
    {
        return subscribe(std::vector<std::string>{topic});
    }

    bool subscribe(const std::vector<std::string>& topics)
    {
        return subscribe(kDefaultHost, topics);
    }

    // 完整版：显式指定发布端主机。端口仍自动扫描发现。
    // 发布端未启动（或中途退出）时，本函数会阻塞等待：以 kConnectRetryInterval
    // 间隔反复扫描端口范围，直到成功连上或 wait_timeout_sec 到期。
    //   wait_timeout_sec <= 0  无限期等待（默认），实现发布/订阅双向等待。
    //   wait_timeout_sec >  0  最多等待这么多秒，超时返回 false。
    // 成功返回 true，实际端口见 port()。
    bool subscribe(const std::string& host, const std::vector<std::string>& topics,
                   double wait_timeout_sec = 0.0)
    {
        ignore_sigpipe();
        const auto wait_start = std::chrono::steady_clock::now();
        auto last_retry_log_ = std::chrono::steady_clock::now();
        for (;;) {
            topic_type_.clear();
            defs_cache_.clear();
            if (fd_ >= 0) {
                ::close(fd_);
                fd_ = -1;
            }
            for (int i = 0; i < kPortScanRange; ++i) {
                if (try_connect_port(host, (uint16_t)(kDefaultPortBase + i), topics))
                    return true;
            }

            if (wait_timeout_sec > 0.0) {
                const double elapsed =
                    std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - wait_start).count();
                if (elapsed >= wait_timeout_sec) {
                    fprintf(stderr,
                            "error: no publisher found on '%s' in port range %u..%u "
                            "(waited %.0fs)\n",
                            host.c_str(),
                            (unsigned)kDefaultPortBase,
                            (unsigned)kDefaultPortBase + (unsigned)kPortScanRange - 1u,
                            elapsed);
                    return false;
                }
            }

            // 尚未找到发布端：限频提示后休眠，下一轮继续探测（无数据就一直等着）。
            const double next_log_ms = 2000.0;   // 提示间隔 2s，避免刷屏
            const double since_last_s =
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - last_retry_log_).count();
            if (since_last_s * 1000.0 >= next_log_ms) {
                fprintf(stderr,
                        "no publisher yet on '%s' (port range %u..%u), retrying...\n",
                        host.c_str(),
                        (unsigned)kDefaultPortBase,
                        (unsigned)kDefaultPortBase + (unsigned)kPortScanRange - 1u);
                last_retry_log_ = std::chrono::steady_clock::now();
            }
            std::this_thread::sleep_for(
                std::chrono::milliseconds(kConnectRetryIntervalMs));
        }
    }

    // 枚举发布端当前连接表中的全部可用 topic（topic + datatype 列表）。
    // 原理：连接发布端并以空订阅列表握手 —— 发布端对空订阅回传全量连接表，
    // 拿到表后立即断开，不接收任何消息帧。发布端未启动（超过 wait_timeout_sec）
    // 或排空后返回 false，out 清空。
    static bool list_all_topics(std::vector<std::pair<std::string, std::string>>& out,
                                double wait_timeout_sec = 0.0)
    {
        out.clear();
        Subscriber tmp;
        if (!tmp.subscribe(kDefaultHost, std::vector<std::string>(), wait_timeout_sec))
            return false;
        for (const auto& kv : tmp.topic_type_)
            out.push_back(kv);
        tmp.disconnect();
        return true;
    }

    // ROS1 风格：subscribe(topic, cb) 一步订阅，回调参数决定反序列化目标。
    // 回调签名末尾参数即为该 topic 的消息结构：
    //   callback_imu0(const Imu&)           -> sensor_msgs/Imu
    //   callback_cam1(const Image&)         -> sensor_msgs/Image
    //   callback_leica(const PointStamped&) -> geometry_msgs/PointStamped
    // subscribe 内部自动把 net_message 解码为对应结构后才调用上层回调函数。
    // 之后用 is_active() / wait() 查询状态或等待接收结束。
    template <typename MSG>
    typename std::enable_if<!std::is_same<MSG, net_message>::value, bool>::type
    subscribe(const std::string& topic,
              bool (*cb)(const MSG&),
              size_t cache_buffer_size = 16)
    {
        if (!subscribe(topic))
            return false;

        // 重新初始化后台接收状态
        {
            std::lock_guard<std::mutex> lk(q_mtx_);
            recv_q_.clear();
            q_closed_ = false;
        }
        // 回调内先把原始帧解码为该 topic 对应的消息结构，再交给上层回调
        callback_ = [this, cb](const net_message& raw) -> bool {
            MSG m;
            if (!decode(raw, m)) {
                fprintf(stderr,
                        "warning: failed to decode '%s' (%s) payload\n",
                        raw.topic.c_str(), raw.data_type.c_str());
                return true;
            }
            return cb(m);
        };
        queue_cap_ = (cache_buffer_size == 0) ? 1 : cache_buffer_size;
        active_.store(true);
        clean_end_.store(false);
        count_ = 0;
        rt_ = std::thread(&Subscriber::reader_loop, this);
        dt_ = std::thread(&Subscriber::dispatcher_loop, this);
        return true;
    }

    // ROS1 风格：subscribe(topic, cb, cache_buffer_size)，
    // 回调直接接收原始 net_message（不做结构化解码）。
    //   topic:             要订阅的话题
    //   cb:                每条消息到达后回调（返回 false 可中止接收）
    //   cache_buffer_size: 回调派发前的消息缓存深度；超出的旧消息被丢弃。
    // 之后用 is_active() / wait() 查询状态或等待接收结束。
    bool subscribe(const std::string& topic,
                   const std::function<bool(const net_message&)>& cb,
                   size_t cache_buffer_size = 16)
    {
        if (!subscribe(topic))
            return false;

        // 重新初始化后台接收状态
        {
            std::lock_guard<std::mutex> lk(q_mtx_);
            recv_q_.clear();
            q_closed_ = false;
        }
        callback_ = cb;
        queue_cap_ = (cache_buffer_size == 0) ? 1 : cache_buffer_size;
        active_.store(true);
        clean_end_.store(false);
        count_ = 0;
        rt_ = std::thread(&Subscriber::reader_loop, this);
        dt_ = std::thread(&Subscriber::dispatcher_loop, this);
        return true;
    }

    // 后台接收/派发是否仍在运行。
    bool is_active() const { return active_.load(); }

    // 阻塞等待后台线程结束（END 帧、对端关闭或调用 disconnect()）。
    void wait()
    {
        if (rt_.joinable())
            rt_.join();
        if (dt_.joinable())
            dt_.join();
        // 后台线程全部汇合后清理缓存的连接表/消息定义（callback 已不再运行）
        topic_type_.clear();
        defs_cache_.clear();
    }

    // 后台模式是否正常结束（收到 END 帧），false 表示连接异常断开。
    bool clean_end() const { return clean_end_.load(); }

    // 后台模式已派发到回调的消息条数。
    long count() const { return count_; }

    // 已连接到的端口（自动发现结果）。
    uint16_t port() const { return connected_port_; }

    bool is_connected() const { return fd_ >= 0; }

    void set_callback(const std::function<bool(const net_message&)>& cb) { callback_ = cb; }

    // 循环接收消息帧并分发到回调，直到 END 帧或对端关闭。
    // 返回处理的 MESSAGE 帧条数；-1 表示网络错误/协议错误。
    long spin()
    {
        if (fd_ < 0)
            return -1;
        long n = 0;
        while (true) {
            net_message msg;
            if (!recv_message(msg))
                break;
            if (!callback_) {
                ++n;
                continue;
            }
            if (!callback_(msg))
                break;
            ++n;
        }
        return n;
    }

    void disconnect()
    {
        if (fd_ >= 0) {
            ::shutdown(fd_, SHUT_RDWR);   // 唤醒可能阻塞在 recv 的后台读取线程
            ::close(fd_);
            fd_ = -1;
        }
        // 主动断开视为正常终止；真正的网络异常不会走到这里
        clean_end_.store(true);

        // 唤醒后台线程：不再有新消息，派发完缓存即退出。
        // 注意：defs_cache_/topic_type_ 由 wait() 在汇合线程后清理，
        //       避免与仍在执行的回调发生竞态。
        {
            std::lock_guard<std::mutex> lk(q_mtx_);
            q_closed_ = true;
        }
        q_cv_.notify_all();
    }

    ~Subscriber()
    {
        if (fd_ >= 0)
            disconnect();
        wait();
    }

    // 反序列化一条消息并以 JSON 打印其结构。
    void dump_json(const net_message& msg)
    {
        if (msg.data.empty())
            return;
        auto it = defs_cache_.find(msg.data_type);
        if (it == defs_cache_.end())
            return;
        const defs_map& defs = it->second;
        bin_reader r{msg.data.data(), msg.data.size()};
        value_node root;
        decode_struct(r, defs, msg.data_type, root);
        print_node(root);
        if (!r.ok)
            fprintf(stderr,
                    "warning: message on '%s' ended with undecoded bytes / parse errors\n",
                    msg.topic.c_str());
    }

    // 从网络消息提取传感器图像原始字节。返回 false 表示非图像类型或解析失败。
    bool extract_image(const net_message& msg, image_payload& out)
    {
        auto it = defs_cache_.find(msg.data_type);
        if (it == defs_cache_.end())
            return false;
        const defs_map& defs = it->second;
        const msg_def* md_p = find_def(defs, msg.data_type);
        if (!md_p)
            return false;
        const msg_def& md = *md_p;

        bin_reader r{msg.data.data(), msg.data.size()};
        out = image_payload();
        out.is_compressed = (msg.data_type == "sensor_msgs/CompressedImage");
        for (size_t i = 0; i < md.fields.size() && r.ok; ++i) {
            const ros_field& f = md.fields[i];
            if (f.name == "header") {
                skip_value(r, defs, f);
            } else if (f.name == "format") {
                read_string_value(r, out.format);
            } else if (f.name == "height") {
                uint32_t v; if (r.read_u32(v)) out.height = v;
            } else if (f.name == "width") {
                uint32_t v; if (r.read_u32(v)) out.width = v;
            } else if (f.name == "encoding") {
                read_string_value(r, out.encoding);
            } else if (f.name == "step") {
                uint32_t v; if (r.read_u32(v)) out.step = v;
            } else if (f.name == "is_bigendian") {
                uint8_t v; if (r.read_u8(v)) out.is_bigendian = (v != 0);
            } else if (f.name == "data") {
                read_bytes_value(r, f, out.data);
            } else {
                skip_value(r, defs, f);
            }
        }
        return r.ok;
    }

    // ---- 具体消息类型的反序列化：net_message -> struct ----
    bool decode(const net_message& msg, Imu& out)
    {
        auto it = defs_cache_.find(msg.data_type);
        if (it == defs_cache_.end())
            return false;
        const defs_map& defs = it->second;
        const msg_def* md = find_def(defs, msg.data_type);
        if (!md)
            return false;

        out = Imu();
        out.sec = msg.sec;
        out.nsec = msg.nsec;
        out.topic = msg.topic;
        out.data_type = msg.data_type;

        bin_reader r{msg.data.data(), msg.data.size()};
        for (size_t i = 0; i < md->fields.size() && r.ok; ++i) {
            const ros_field& f = md->fields[i];
            if (f.name == "header") {
                read_header(r, defs, f, out.header);
            } else if (f.name == "orientation") {
                read_quaternion(r, defs, f, out.orientation_x, out.orientation_y,
                                out.orientation_z, out.orientation_w);
            } else if (f.name == "angular_velocity") {
                read_vector3(r, defs, f, out.angular_velocity_x,
                             out.angular_velocity_y, out.angular_velocity_z);
            } else if (f.name == "linear_acceleration") {
                read_vector3(r, defs, f, out.linear_acceleration_x,
                             out.linear_acceleration_y, out.linear_acceleration_z);
            } else {
                skip_value(r, defs, f);
            }
        }
        return r.ok;
    }

    bool decode(const net_message& msg, Image& out)
    {
        auto it = defs_cache_.find(msg.data_type);
        if (it == defs_cache_.end())
            return false;
        const defs_map& defs = it->second;
        const msg_def* md = find_def(defs, msg.data_type);
        if (!md)
            return false;

        out = Image();
        out.sec = msg.sec;
        out.nsec = msg.nsec;
        out.topic = msg.topic;
        out.data_type = msg.data_type;

        bin_reader r{msg.data.data(), msg.data.size()};
        for (size_t i = 0; i < md->fields.size() && r.ok; ++i) {
            const ros_field& f = md->fields[i];
            if (f.name == "header") {
                read_header(r, defs, f, out.header);
            } else if (f.name == "height") {
                uint32_t v;
                if (!r.read_u32(v)) { r.ok = false; break; }
                out.height = v;
            } else if (f.name == "width") {
                uint32_t v;
                if (!r.read_u32(v)) { r.ok = false; break; }
                out.width = v;
            } else if (f.name == "encoding") {
                read_string_value(r, out.encoding);
            } else if (f.name == "is_bigendian") {
                uint8_t v;
                if (!r.read_u8(v)) { r.ok = false; break; }
                out.is_bigendian = (v != 0);
            } else if (f.name == "step") {
                uint32_t v;
                if (!r.read_u32(v)) { r.ok = false; break; }
                out.step = v;
            } else if (f.name == "data") {
                read_bytes_value(r, f, out.data);
            } else {
                skip_value(r, defs, f);
            }
        }
        return r.ok;
    }

    bool decode(const net_message& msg, PointStamped& out)
    {
        auto it = defs_cache_.find(msg.data_type);
        if (it == defs_cache_.end())
            return false;
        const defs_map& defs = it->second;
        const msg_def* md = find_def(defs, msg.data_type);
        if (!md)
            return false;

        out = PointStamped();
        out.sec = msg.sec;
        out.nsec = msg.nsec;
        out.topic = msg.topic;
        out.data_type = msg.data_type;

        bin_reader r{msg.data.data(), msg.data.size()};
        for (size_t i = 0; i < md->fields.size() && r.ok; ++i) {
            const ros_field& f = md->fields[i];
            if (f.name == "header") {
                read_header(r, defs, f, out.header);
            } else if (f.name == "point") {
                read_vector3(r, defs, f, out.point_x, out.point_y, out.point_z);
            } else {
                skip_value(r, defs, f);
            }
        }
        return r.ok;
    }

    bool decode(const net_message& msg, PointCloud2& out)
    {
        auto it = defs_cache_.find(msg.data_type);
        if (it == defs_cache_.end())
            return false;
        const defs_map& defs = it->second;
        const msg_def* md = find_def(defs, msg.data_type);
        if (!md)
            return false;

        out = PointCloud2();
        out.sec = msg.sec;
        out.nsec = msg.nsec;
        out.topic = msg.topic;
        out.data_type = msg.data_type;

        bin_reader r{msg.data.data(), msg.data.size()};
        for (size_t i = 0; i < md->fields.size() && r.ok; ++i) {
            const ros_field& f = md->fields[i];
            if (f.name == "header") {
                read_header(r, defs, f, out.header);
            } else if (f.name == "height") {
                uint32_t v;
                if (!r.read_u32(v)) { r.ok = false; break; }
                out.height = v;
            } else if (f.name == "width") {
                uint32_t v;
                if (!r.read_u32(v)) { r.ok = false; break; }
                out.width = v;
            } else if (f.name == "fields") {
                // PointField[]：先行读出数组长度，再逐元素读取
                uint32_t count = f.is_fixed_array ? (uint32_t)f.fixed_len : 0;
                if (!f.is_fixed_array) {
                    uint32_t c;
                    if (!r.read_u32(c)) { r.ok = false; break; }
                    count = c;
                }
                if (count > r.remaining()) { r.ok = false; break; }
                out.fields.reserve(count);
                for (uint32_t k = 0; k < count && r.ok; ++k) {
                    PointField pf;
                    if (!read_point_field(r, defs, f, pf))
                        break;
                    out.fields.push_back(pf);
                }
            } else if (f.name == "is_bigendian") {
                uint8_t v;
                if (!r.read_u8(v)) { r.ok = false; break; }
                out.is_bigendian = (v != 0);
            } else if (f.name == "point_step") {
                uint32_t v;
                if (!r.read_u32(v)) { r.ok = false; break; }
                out.point_step = v;
            } else if (f.name == "row_step") {
                uint32_t v;
                if (!r.read_u32(v)) { r.ok = false; break; }
                out.row_step = v;
            } else if (f.name == "data") {
                read_bytes_value(r, f, out.data);
            } else if (f.name == "is_dense") {
                uint8_t v;
                if (!r.read_u8(v)) { r.ok = false; break; }
                out.is_dense = (v != 0);
            } else {
                skip_value(r, defs, f);
            }
        }
        return r.ok;
    }

private:
    // 与单个端口完成 TCP 连接 + SUBSCRIBE/CONNECTION 握手。
    // 失败时静默关闭连接并返回 false（用于端口扫描）；
    // 成功时占用 fd_ 并记录 connected_port_。
    bool try_connect_port(const std::string& host, uint16_t port,
                          const std::vector<std::string>& topics)
    {
        int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) {
            perror("socket");
            return false;
        }
        // 握手设置 2s 超时：扫描到非本协议端口时避免无限阻塞
        struct timeval tv;
        tv.tv_sec = 2;
        tv.tv_usec = 0;
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        sockaddr_in addr;
        std::memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
            struct hostent* he = gethostbyname(host.c_str());
            if (!he) {
                ::close(fd);
                return false;
            }
            std::memcpy(&addr.sin_addr, he->h_addr, he->h_length);
        }

        if (::connect(fd, (const sockaddr*)&addr, sizeof(addr)) < 0) {
            ::close(fd);
            return false;
        }

        // 发送 SUBSCRIBE 帧：u32 count + 若干 u32 len/topic
        std::string payload;
        put_u32(payload, (uint32_t)topics.size());
        for (const auto& t : topics)
            put_str(payload, t);
        if (!write_frame(fd, FRAME_SUBSCRIBE, payload)) {
            ::close(fd);
            return false;
        }

        // 接收 CONNECTION 帧：连接表（topic/datatype/msg_def）
        uint8_t kind = 0;
        std::string conn;
        if (!read_frame(fd, kind, conn) || kind != FRAME_CONNECTION) {
            ::close(fd);
            return false;
        }

        const char* p = conn.data();
        size_t off = 0;
        uint32_t nconn = 0;
        if (!get_u32(p, conn.size(), off, nconn)) {
            ::close(fd);
            return false;
        }
        for (uint32_t i = 0; i < nconn; ++i) {
            std::string topic, datatype, msg_def;
            if (!get_str(p, conn.size(), off, topic) ||
                !get_str(p, conn.size(), off, datatype) ||
                !get_str(p, conn.size(), off, msg_def)) {
                ::close(fd);
                return false;
            }
            topic_type_[topic] = datatype;
            // 同一个 datatype 只解析一次定义
            if (defs_cache_.find(datatype) == defs_cache_.end()) {
                defs_map parsed;
                parse_all_definitions(msg_def, datatype, parsed);
                defs_cache_[datatype] = std::move(parsed);
            }
        }

        // 握手完成：取消握手超时，恢复默认阻塞读
        tv.tv_sec = 0;
        tv.tv_usec = 0;
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        fd_ = fd;
        connected_port_ = port;
        printf("connected     : %s:%u\n", host.c_str(), port);
        printf("connections   : %zu negotiated\n\n", topic_type_.size());
        return true;
    }

    // 读取并解析一条 MESSAGE 帧。返回 false 表示 END 帧、对端关闭或协议错误。
    bool recv_message(net_message& msg)
    {
        uint8_t kind = 0;
        std::string payload;
        if (!read_frame(fd_, kind, payload))
            return false;   // 对端关闭或读错误
        if (kind == FRAME_END) {
            clean_end_.store(true);
            return false;   // 正常结束
        }
        if (kind != FRAME_MESSAGE)
            return false;   // 未知帧类型 -> 协议错误

        const char* p = payload.data();
        size_t off = 0;
        std::string raw;
        if (!get_u64(p, payload.size(), off, msg.sec) ||
            !get_u64(p, payload.size(), off, msg.nsec) ||
            !get_str(p, payload.size(), off, msg.topic) ||
            !get_str(p, payload.size(), off, raw)) {
            fprintf(stderr, "error: malformed MESSAGE frame from publisher\n");
            return false;
        }
        msg.data.assign(raw.begin(), raw.end());

        auto it = topic_type_.find(msg.topic);
        if (it != topic_type_.end())
            msg.data_type = it->second;
        return true;
    }

    // 后台接收线程：读帧并放入有界缓存队列（cache_buffer_size 深度）。
    void reader_loop()
    {
        while (true) {
            net_message msg;
            if (!recv_message(msg))
                break;
            {
                std::unique_lock<std::mutex> lk(q_mtx_);
                if (q_closed_)
                    break;
                if (recv_q_.size() >= queue_cap_)
                    recv_q_.pop_front();      // 缓存满：丢弃最旧
                recv_q_.push_back(std::move(msg));
            }
            q_cv_.notify_one();
        }
        {
            std::lock_guard<std::mutex> lk(q_mtx_);
            q_closed_ = true;
        }
        q_cv_.notify_all();
    }

    // 后台派发线程：从缓存取出消息并调用回调。
    void dispatcher_loop()
    {
        while (true) {
            net_message msg;
            {
                std::unique_lock<std::mutex> lk(q_mtx_);
                q_cv_.wait(lk, [this] { return q_closed_ || !recv_q_.empty(); });
                if (recv_q_.empty() && q_closed_)
                    break;
                msg = std::move(recv_q_.front());
                recv_q_.pop_front();
            }
            if (!callback_ || !callback_(msg))
                break;
            count_.fetch_add(1, std::memory_order_relaxed);
        }
        active_.store(false);
    }

    int fd_ = -1;
    uint16_t connected_port_ = 0;
    std::map<std::string, std::string> topic_type_;   // topic -> datatype
    std::map<std::string, defs_map> defs_cache_;      // datatype -> parsed defs
    std::function<bool(const net_message&)> callback_;

    //    ---- ROS1 风格后台订阅（subscribe(topic, cb, cap) 自动使用） ----
    std::thread rt_;                      // 接收线程
    std::thread dt_;                      // 派发线程
    std::mutex q_mtx_;
    std::condition_variable q_cv_;
    std::deque<net_message> recv_q_;      // 有界消息队列
    size_t queue_cap_ = 16;               // cache_buffer_size
    bool q_closed_ = true;                // 队列是否已关闭（默认未运行）
    std::atomic<bool> active_{false};     // 后台线程是否存活
    std::atomic<long> count_{0};          // 已派发消息条数
    std::atomic<bool> clean_end_{false};  // 是否正常收到 END 帧
};

} // namespace bag_player

#endif // PLAYER_H