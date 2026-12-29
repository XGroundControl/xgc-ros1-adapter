find_package(xgc_xrpc 0.2.0 REQUIRED CONFIG COMPONENTS http)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIDAR_CONTROL_JSONCPP REQUIRED IMPORTED_TARGET jsoncpp)
target_link_libraries(xgc_scene_lidar PUBLIC xgc_xrpc::http PRIVATE PkgConfig::LIDAR_CONTROL_JSONCPP)
