cmake_minimum_required(VERSION 3.10.0)
project(bag_reader VERSION 0.1.0 LANGUAGES C CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# 未显式指定安装前缀时，默认安装到用户本地目录（无需 sudo）：
#   cmake --install build                 -> $HOME/.local
#   显式覆盖：-DCMAKE_INSTALL_PREFIX=/x  或  --prefix /x
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "$ENV{HOME}/.local" CACHE PATH "Install prefix" FORCE)
endif()

# 第三方 bag_rdr 依赖：lz4（pkg-config）与 bz2（系统库）；OpenCV 由 player.hpp 使用。
find_package(OpenCV REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)

# 可选依赖：PCL。
#  - common        必需：player.hpp 的 to_pcl_cloud()（PointCloud2 -> pcl::PointCloud）
#  - visualization 可选：bag_subscriber 的 PCL 点云查看器（依赖 VTK）
find_package(PCL QUIET COMPONENTS common)
if(PCL_FOUND)
    find_package(PCL QUIET COMPONENTS visualization)
endif()
if(PCL_FOUND AND PCL_VISUALIZATION_FOUND)
    message(STATUS "PCL found (common + visualization): to_pcl_cloud() and point cloud viewer enabled")
elseif(PCL_FOUND)
    message(STATUS "PCL common found: to_pcl_cloud() enabled (point cloud viewer disabled)")
else()
    message(STATUS "PCL not found: PointCloud2 -> PCL conversion (to_pcl_cloud) disabled")
endif()

# 可选依赖：Qt6（Widgets）。visualize 程序基于 Qt 构建 GUI。
# 未找到 Qt 时跳过 visualize 目标，不影响其余功能。
find_package(Qt6 QUIET COMPONENTS Widgets OpenGLWidgets)
if(Qt6_FOUND)
    message(STATUS "Qt6 found: visualize (Qt Widgets demo) enabled")
else()
    message(STATUS "Qt6 not found: visualize target skipped")
endif()

# 可选依赖：VTK（GUISupportQt）。visualize 右半 3D 区域使用 QVTKOpenGLNativeWidget
# 内嵌 VTK 渲染器（与 rviz 同技术栈）。未找到时 visualize 仍可构建，3D 区域
# 退化为占位面板（仅不影响界面框架本身）。
if(Qt6_FOUND)
    find_package(VTK QUIET COMPONENTS GUISupportQt)
    if(VTK_FOUND AND VTK_GUISupportQt_FOUND)
        message(STATUS "VTK GUISupportQt found: visualize 3D view enabled")
    else()
        message(STATUS "VTK GUISupportQt not found: visualize 3D view disabled (placeholder only)")
    endif()
endif()

# 公共同有定义：bag_rdr 独立模式 + 系统 lz4（HEADER 解析时必须同时成立）。
set(BAG_COMMON_DEFS
    BAG_RDR_NO_ROS
    BAG_RDR_USE_SYSTEM_LZ4
)

# ==========================================================================
# bag_rdr 静态库：ROS1 bag 文件解析核心（第三方面向第三方开源算法）。
# 导出为 bag_reader::bag_rdr，供其他工程单独复用（仅解析、无网络/可视化）。
# ==========================================================================
add_library(bag_rdr STATIC third_party/bag_rdr/bag_rdr.cpp)
add_library(bag_reader::bag_rdr ALIAS bag_rdr)

target_compile_definitions(bag_rdr PUBLIC ${BAG_COMMON_DEFS})
target_include_directories(bag_rdr PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/bag_rdr>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/bag_rdr/deps/common_cxx>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(bag_rdr PUBLIC PkgConfig::LZ4 bz2)
target_compile_features(bag_rdr PUBLIC cxx_std_11)

# ==========================================================================
# bag_player 接口库：player.hpp（Publisher / Subscriber / to_cv_mat / to_pcl_cloud）
# 全为 header-only。导出为 bag_reader::bag_player，依赖 bag_rdr + OpenCV core/imgproc
# （找到 PCL 时追加 pcl_common），是其他工程使用时的推荐目标。
# ==========================================================================
add_library(bag_player INTERFACE)
add_library(bag_reader::bag_player ALIAS bag_player)

if(PCL_FOUND)
    target_compile_definitions(bag_player INTERFACE ${BAG_COMMON_DEFS} BAG_PLAYER_HAVE_PCL)
else()
    target_compile_definitions(bag_player INTERFACE ${BAG_COMMON_DEFS})
endif()
target_include_directories(bag_player INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/bag_rdr>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/bag_rdr/deps/common_cxx>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
if(PCL_FOUND)
    target_link_libraries(bag_player INTERFACE bag_rdr opencv_core opencv_imgproc pcl_common)
    target_compile_features(bag_player INTERFACE cxx_std_14)
else()
    target_link_libraries(bag_player INTERFACE bag_rdr opencv_core opencv_imgproc)
    target_compile_features(bag_player INTERFACE cxx_std_11)
endif()

# ==========================================================================
# 发布端 bag_reader：解析并发布 bag 数据（无 GUI / 无反序列化）。
# 对应 src/publish.cpp。
# ==========================================================================
add_executable(bag_reader src/publish.cpp)
target_link_libraries(bag_reader PRIVATE bag_player)
target_compile_features(bag_reader PRIVATE cxx_std_11)

# ==========================================================================
# 订阅端 bag_subscriber：通过 TCP 订阅发布端数据并反序列化，图像用 OpenCV
# 可视化；点云（sensor_msgs/PointCloud2）转为 PCL 点云后用 PCLVisualizer 显示
# （需 PCL + VTK，见上方 PCL 探测）。
# 对应 src/subscribe.cpp。
# ==========================================================================
add_executable(bag_subscriber src/subscribe.cpp)
target_link_libraries(bag_subscriber PRIVATE bag_player opencv_highgui)
target_compile_features(bag_subscriber PRIVATE cxx_std_14)
if(PCL_FOUND AND PCL_VISUALIZATION_FOUND)
    target_compile_definitions(bag_subscriber PRIVATE BAG_PLAYER_HAVE_PCL_VIZ)
    target_link_libraries(bag_subscriber PRIVATE pcl_visualization)
endif()

# ==========================================================================
# visualize：基于 Qt Widgets 的独立可视化程序  ->  可执行名 rviz。
# 对应 src/visualize.cpp。仿 rviz 布局：左半信息列表 + 右半 3D 视图
# （QVTKOpenGLNativeWidget 内嵌 VTK 渲染器）。
# 需要 Qt6（见上方探测），未找到 Qt6 时该目标不生成。
# ==========================================================================
if(Qt6_FOUND)
    add_executable(rviz
        src/visualize.cpp
        include/visualize.h)
    set_target_properties(rviz PROPERTIES AUTOMOC ON)   # Q_OBJECT 需要 moc
    target_link_libraries(rviz PRIVATE
        bag_player
        Qt6::Widgets Qt6::OpenGLWidgets)
    target_compile_features(rviz PRIVATE cxx_std_17)
    if(VTK_FOUND AND VTK_GUISupportQt_FOUND)
        target_compile_definitions(rviz PRIVATE BAG_PLAYER_HAVE_VTK_VIZ)
        target_link_libraries(rviz PRIVATE VTK::GUISupportQt VTK::RenderingAnnotation)
    endif()
endif()

# ==========================================================================
# 安装与导出：让本工程可安装到本地并由其他 CMake 工程通过 find_package 导入。
#
#   构建并安装：
#     cmake -S . -B build
#     cmake --build build
#     cmake --install build                # 默认安装到 $HOME/.local
#
#   其他工程中使用：
#     cmake -B app-build -DCMAKE_PREFIX_PATH=$HOME/.local
#     find_package(bag_reader REQUIRED)
#     target_link_libraries(app PRIVATE bag_reader::bag_player)
#     # 仅需 bag 解析时可链接 bag_reader::bag_rdr
# ==========================================================================

# 头文件：player.hpp / bag_rdr.hpp / common/*.hpp
install(FILES include/player.hpp
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES third_party/bag_rdr/bag_rdr.hpp
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY third_party/bag_rdr/deps/common_cxx/common
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
        FILES_MATCHING PATTERN "*.hpp")

# 库与可执行文件
install(TARGETS bag_rdr bag_player
        EXPORT bag_readerTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS bag_reader bag_subscriber
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
if(Qt6_FOUND)
    install(TARGETS rviz
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

# 导出目标：find_package 后得到 bag_reader::bag_rdr / bag_reader::bag_player
install(EXPORT bag_readerTargets
        FILE bag_readerTargets.cmake
        NAMESPACE bag_reader::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/bag_reader)

# 包配置与版本文件
configure_package_config_file(
    cmake/bag_readerConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/bag_readerConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/bag_reader)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/bag_readerConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion)
install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/bag_readerConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/bag_readerConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/bag_reader)