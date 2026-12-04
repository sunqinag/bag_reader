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
# bag_player 接口库：player.hpp（Publisher / Subscriber / to_cv_mat）全为
# header-only。导出为 bag_reader::bag_player，依赖 bag_rdr + OpenCV core/imgproc，
# 是其他工程使用时的推荐目标。
# ==========================================================================
add_library(bag_player INTERFACE)
add_library(bag_reader::bag_player ALIAS bag_player)

target_compile_definitions(bag_player INTERFACE ${BAG_COMMON_DEFS})
target_include_directories(bag_player INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/bag_rdr>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/bag_rdr/deps/common_cxx>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(bag_player INTERFACE bag_rdr opencv_core opencv_imgproc)
target_compile_features(bag_player INTERFACE cxx_std_11)

# ==========================================================================
# 发布端 bag_reader：解析并发布 bag 数据（无 GUI / 无反序列化）。
# 对应 src/publish.cpp。
# ==========================================================================
add_executable(bag_reader src/publish.cpp)
target_link_libraries(bag_reader PRIVATE bag_player)
target_compile_features(bag_reader PRIVATE cxx_std_11)

# ==========================================================================
# 订阅端 bag_subscriber：通过 TCP 订阅发布端数据并反序列化，图像用 OpenCV 可视化。
# 对应 src/subscribe.cpp。
# ==========================================================================
add_executable(bag_subscriber src/subscribe.cpp)
target_link_libraries(bag_subscriber PRIVATE bag_player opencv_highgui)
target_compile_features(bag_subscriber PRIVATE cxx_std_11)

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