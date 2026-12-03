#ifndef PLAYER_H
#define PLAYER_H

// bag_player::Player
//
// Real-time (timestamp-throttled) ROS1 bag playback with a plain-C++ (no ROS
// headers) deserializer that turns each message payload into JSON text using
// the msg definition embedded in the bag. Image payloads
// (sensor_msgs/Image / sensor_msgs/CompressedImage) can be extracted as raw
// bytes for external visualization; this header itself stays OpenCV-free.

#include "bag_rdr.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <thread>
#include <vector>

namespace bag_player
{

// ---- msg definition parsing -------------------------------------------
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

// ---- binary reader -----------------------------------------------------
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

// ---- value node ---------------------------------------------------------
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

class Player
{
public:
    struct Options
    {
        double rate = 1.0;          // playback speed multiplier
        double start_offset = 0.0;  // seconds to skip from the start
        bool no_wait = false;       // disable real-time pacing
        bool no_decode = false;     // metadata only
        std::vector<std::string> topics;
    };

    // Decoded image payload, OpenCV-free on purpose.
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

    bool open(const std::string& path)
    {
        if (bag_.open(path.c_str())) {
            bag_path_ = path;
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

    // Iterate the bag in real time. on_message is called once per message
    // right after the pacing sleep; return false from it to stop early.
    // Returns the number of messages handed to the callback.
    size_t play(const std::function<bool(const bag_rdr::message&)>& on_message)
    {
        bag_rdr::view view = bag_.get_view();
        if (!opts_.topics.empty())
            view.set_topics(opts_.topics);
        if (opts_.start_offset > 0.0) {
            double start = start_time() + opts_.start_offset;
            view.with_start_time(common::timestamp{start});
        }

        const double play_start = (opts_.start_offset > 0.0)
            ? start_time() + opts_.start_offset : start_time();
        const auto wall_start = std::chrono::steady_clock::now();

        size_t n = 0;
        for (const auto& msg : view) {
            if (!opts_.no_wait) {
                double target = (msg.stamp.to_double() - play_start) / opts_.rate;
                double wall_now = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - wall_start).count();
                if (target > wall_now)
                    std::this_thread::sleep_for(
                        std::chrono::duration<double>(target - wall_now));
            }
            if (!on_message(msg))
                break;
            ++n;
        }
        return n;
    }

    // Deserialize one message payload and print its decoded JSON text.
    void dump_json(const bag_rdr::message& msg)
    {
        if (msg.message_data_block.size() == 0)
            return;
        const std::string type_name = msg.data_type().to_string();
        const defs_map& defs = definitions_for(msg);
        bin_reader r{msg.message_data_block.data(), msg.message_data_block.size()};
        value_node root;
        decode_struct(r, defs, type_name, root);
        print_node(root);
        if (!r.ok)
            fprintf(stderr,
                    "warning: message on '%s' ended with undecoded bytes / parse errors\n",
                    msg.topic().to_string().c_str());
    }

    // Extract a sensor_msgs/Image or sensor_msgs/CompressedImage payload.
    // Returns false when the message is not a supported image type.
    bool extract_image(const bag_rdr::message& msg, image_payload& out)
    {
        std::string type = msg.data_type().to_string();
        if (type != "sensor_msgs/Image" && type != "sensor_msgs/CompressedImage")
            return false;
        const defs_map& defs = definitions_for(msg);
        const std::string& top_type = type;
        const msg_def* md_p = find_def(defs, top_type);
        if (!md_p)
            return false;
        const msg_def& md = *md_p;

        bin_reader r{msg.message_data_block.data(), msg.message_data_block.size()};
        out.is_compressed = (type == "sensor_msgs/CompressedImage");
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

private:
    // ---- defs cache ---------------------------------------------------------
    const defs_map& definitions_for(const bag_rdr::message& msg)
    {
        std::string type = msg.data_type().to_string();
        auto it = defs_cache_.find(type);
        if (it == defs_cache_.end()) {
            defs_map parsed;
            parse_all_definitions(msg.message_definition().to_string(), type, parsed);
            it = defs_cache_.emplace(type, std::move(parsed)).first;
        }
        return it->second;
    }

    // ---- msg definition parsing ---------------------------------------------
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

    // ---- decoding helpers ---------------------------------------------------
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

    static void decode_value(bin_reader& r, const defs_map& defs,
                             const std::string& type, value_node& out)
    {
        const std::string base = type;
        if (is_primitive(base)) {
            decode_scalar(r, base, out);
        } else {
            decode_struct(r, defs, base, out);
        }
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
                size_t el = (f.type == "time" || f.type == "duration") ? 8 : primitive_size(f.type);
                for (uint32_t i = 0; i < count; ++i) {
                    if (f.type == "string") {
                        uint32_t len;
                        if (!r.read_u32(len)) { r.ok = false; return; }
                        r.skip(len);
                    } else if (f.type == "time" || f.type == "duration") {
                        r.skip(8);
                    } else {
                        r.skip(el);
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

    // ---- image field readers -------------------------------------------------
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

    bag_rdr bag_;
    std::string bag_path_;
    Options opts_;
    std::map<std::string, defs_map> defs_cache_;
};

} // namespace bag_player

#endif // PLAYER_H