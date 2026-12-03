cmake_minimum_required(VERSION 3.10.0)
project(bag_reader VERSION 0.1.0 LANGUAGES C CXX)

find_package(OpenCV REQUIRED)

add_executable(bag_reader
    main.cpp
    third_party/bag_rdr/bag_rdr.cpp
)

# bag_rdr in standalone mode: no ROS serialization, use system lz4.
target_compile_definitions(bag_reader PRIVATE
    BAG_RDR_NO_ROS
    BAG_RDR_USE_SYSTEM_LZ4
)

target_include_directories(bag_reader PRIVATE
    include
    third_party/bag_rdr
    third_party/bag_rdr/deps/common_cxx
    ${OpenCV_INCLUDE_DIRS}
)

# Compressed bag support: bz2 (system) and lz4 (via pkg-config).
find_package(PkgConfig REQUIRED)
pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)

target_include_directories(bag_reader PRIVATE ${LZ4_INCLUDE_DIRS})
target_link_libraries(bag_reader PRIVATE PkgConfig::LZ4 bz2)
target_link_libraries(bag_reader PRIVATE ${OpenCV_LIBS})

target_compile_features(bag_reader PRIVATE cxx_std_11)