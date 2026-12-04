cmake_minimum_required(VERSION 3.10.0)
project(bag_reader VERSION 0.1.0 LANGUAGES C CXX)

find_package(OpenCV REQUIRED)

# 公共依赖：bag_rdr 独立模式 + 系统 lz4/bz2。
set(BAG_RDR_SRC third_party/bag_rdr/bag_rdr.cpp)
set(BAG_COMMON_DEFS
    BAG_RDR_NO_ROS
    BAG_RDR_USE_SYSTEM_LZ4
)
set(BAG_COMMON_INCLUDES
    include
    third_party/bag_rdr
    third_party/bag_rdr/deps/common_cxx
)

# Compressed bag support: bz2 (system) and lz4 (via pkg-config).
find_package(PkgConfig REQUIRED)
pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)

# ==========================================================================
# 发布端 bag_reader：解析并发布 bag 数据（无 GUI / 无反序列化）。
# 对应 src/publish.cpp。
# ==========================================================================
add_executable(bag_reader
    src/publish.cpp
    ${BAG_RDR_SRC}
)

target_compile_definitions(bag_reader PRIVATE ${BAG_COMMON_DEFS})
# player.hpp 提供 Image -> cv::Mat 的转换（to_cv_mat），
# 发布端只解析该头文件类型、不实例化，因此仅需头文件路径、不链接 OpenCV。
target_include_directories(bag_reader PRIVATE
    ${BAG_COMMON_INCLUDES}
    ${LZ4_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(bag_reader PRIVATE PkgConfig::LZ4 bz2)

target_compile_features(bag_reader PRIVATE cxx_std_11)

# ==========================================================================
# 订阅端 bag_subscriber：通过 TCP 订阅发布端数据并反序列化（不接触 bag）。
# 图像用 OpenCV 可视化。完全独立于 bag_rdr，仅依赖网络协议。
# ==========================================================================
add_executable(bag_subscriber
    src/subscribe.cpp
)

target_compile_definitions(bag_subscriber PRIVATE
    BAG_RDR_NO_ROS
)
target_include_directories(bag_subscriber PRIVATE
    include
    third_party/bag_rdr
    third_party/bag_rdr/deps/common_cxx
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(bag_subscriber PRIVATE ${OpenCV_LIBS})

target_compile_features(bag_subscriber PRIVATE cxx_std_11)