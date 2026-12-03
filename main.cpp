 // bag_reader test driver.
//
// Reads one ROS1 bag file, dumps every message's deserialized data as JSON and
// visualizes sensor_msgs/Image and sensor_msgs/CompressedImage payloads with
// OpenCV. All decoding/playback logic lives in include/player.hpp (Player).

#include "player.hpp"

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace
{

// Map a sensor_msgs/Image encoding string to an OpenCV matrix type.
// Returns CV_8UC3 when unknown; the caller must not rely on exactness.
static int cv_type_for_encoding(const std::string& enc)
{
    if (enc == "mono8" || enc == "gray" || enc == "8UC1")
        return CV_8UC1;
    if (enc == "mono16" || enc == "16UC1")
        return CV_16UC1;
    if (enc == "bgr8" || enc == "rgb8" || enc == "8UC3")
        return CV_8UC3;
    if (enc == "bgra8" || enc == "rgba8" || enc == "8UC4")
        return CV_8UC4;
    return CV_8UC3;
}

static int channels_of(int cv_type)
{
    return CV_MAT_CN(cv_type);
}

// Build a cv::Mat analog for sensor_msgs/Image (handles explicit step so padded
// rows are copied into a contiguous image). Returns false on size mismatch.
static bool image_payload_to_mat(const bag_player::Player::image_payload& img, cv::Mat& out)
{
    if (img.is_compressed || img.width == 0 || img.height == 0 || img.data.empty())
        return false;

    int type = cv_type_for_encoding(img.encoding);
    int ch   = channels_of(type);
    if (type == CV_16UC1) {
        if (img.data.size() < (size_t)img.height * img.step)
            return false;
        cv::Mat src((int)img.height, (int)img.width, CV_16UC1,
                    const_cast<char*>(img.data.data()), img.step);
        // normalize 16-bit to 8-bit for display
        cv::Mat tmp;
        cv::normalize(src, tmp, 0, 255, cv::NORM_MINMAX, CV_8UC1);
        out = tmp;
        return true;
    }

    size_t need = (size_t)img.height * (img.step ? img.step : (size_t)img.width * ch);
    if (img.data.size() < need)
        return false;

    cv::Mat src((int)img.height, (int)img.width, type,
                const_cast<char*>(img.data.data()),
                img.step ? (size_t)img.step : 0);
    out = src.clone();   // clone() drops any row padding

    if (img.encoding == "rgb8" || img.encoding == "8UC3")
        cv::cvtColor(out, out, cv::COLOR_RGB2BGR);
    else if (img.encoding == "rgba8")
        cv::cvtColor(out, out, cv::COLOR_RGBA2BGRA);
    return true;
}

// Display one message payload when it is an image; returns true when handled.
static bool try_show_image(bag_player::Player& player,
                           const bag_rdr::message& msg,
                           bool gui)
{
    bag_player::Player::image_payload img;
    if (!player.extract_image(msg, img))
        return false;
    if (!gui)
        return true;

    cv::Mat frame;
    if (img.is_compressed) {
        std::vector<unsigned char> buf(img.data.begin(), img.data.end());
        frame = cv::imdecode(buf, cv::IMREAD_COLOR);
    } else {
        if (!image_payload_to_mat(img, frame))
            frame = cv::Mat();
    }

    if (frame.empty()) {
        fprintf(stderr, "  [gui] could not decode %s payload (%zu bytes)\n",
                img.is_compressed ? "CompressedImage" : "Image",
                img.data.size());
        return true;
    }

    std::string win = msg.topic().to_string();
    cv::imshow(win.c_str(), frame);
    int key = cv::waitKey(1);
    if (key == 27 || key == 'q') {
        fprintf(stderr, "  [gui] quitting on user request\n");
        std::exit(EXIT_SUCCESS);
    }
    return true;
}

static void print_usage(const char* prog)
{
    fprintf(stderr,
            "Usage: %s [options] <ros1.bag> [topic ...]\n"
            "Test driver: dump every message as JSON and visualize images via OpenCV.\n"
            "Options:\n"
            "  --rate <x>     playback speed multiplier (default 1.0, e.g. 2 = 2x speed)\n"
            "  --start <sec>  skip this many seconds into the bag before playing\n"
            "  --info         print bag metadata (all topics, connections) and exit\n"
            "  --no-wait      iterate as fast as possible (no real-time pacing)\n"
            "  --no-gui       do not open any visualization windows\n"
            "  --no-decode    do not deserialize payloads (metadata + headers only)\n",
            prog);
}

} // namespace

int main(int argc, char** argv)
{
    bag_player::Player::Options opts;
    bool gui = true;
    bool no_decode = false;
    bool info_only = false;
    std::string bag_file;
    std::vector<std::string> topics;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--rate" && i + 1 < argc) {
            opts.rate = std::atof(argv[++i]);
            if (opts.rate <= 0.0)
                opts.rate = 1.0;
        } else if (a == "--start" && i + 1 < argc) {
            opts.start_offset = std::atof(argv[++i]);
        } else if (a == "--info") {
            info_only = true;
        } else if (a == "--no-wait") {
            opts.no_wait = true;
        } else if (a == "--no-gui") {
            gui = false;
        } else if (a == "--no-decode") {
            no_decode = true;
        } else if (a == "-h" || a == "--help") {
            print_usage(argv[0]);
            return EXIT_SUCCESS;
        } else if (bag_file.empty()) {
            bag_file = a;
        } else {
            topics.push_back(a);
        }
    }

    if (bag_file.empty()) {
        print_usage(argv[0]);
        return EXIT_FAILURE;
    }

    opts.topics = topics;
    bag_player::Player player;
    player.set_options(opts);

    if (!player.open(bag_file)) {
        fprintf(stderr, "error: failed to open bag file '%s'\n", bag_file.c_str());
        return EXIT_FAILURE;
    }

    player.print_metadata();

    if (info_only)
        return EXIT_SUCCESS;

    printf("\n== playback ==\n");
    if (opts.no_wait)
        printf("(no real-time pacing -- --no-wait set)\n");
    size_t count = 0;
    size_t total_bytes = 0;
    size_t images_shown = 0;

    player.play([&](const bag_rdr::message& msg) {
        printf("\n[%7zu] t=%.9f %-40s %-32s %8zu bytes\n",
               count,
               msg.stamp.to_double(),
               msg.topic().to_string().c_str(),
               msg.data_type().to_string().c_str(),
               msg.message_data_block.size());
        fflush(stdout);
        total_bytes += msg.message_data_block.size();

        if (!no_decode && msg.message_data_block.size() > 0) {
            player.dump_json(msg);
            printf("\n");
            fflush(stdout);
        }

        if (try_show_image(player, msg, gui)) {
            ++images_shown;
            if (gui) {
                const std::string t = msg.data_type().to_string();
                printf("  [gui] %s image on '%s' opened in window\n",
                       (t == "sensor_msgs/CompressedImage") ? "compressed" : "raw",
                       msg.topic().to_string().c_str());
            }
        }
        ++count;
        return true;
    });

    printf("\nviewed      : %zu messages, %zu bytes payload, %zu image payloads\n",
           count, total_bytes, images_shown);

    if (gui && images_shown > 0) {
        fprintf(stderr, "press any key in the image windows to finish; 'q'/ESC quits early\n");
        cv::waitKey(0);
    }
    return EXIT_SUCCESS;
}