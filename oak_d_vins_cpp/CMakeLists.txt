cmake_minimum_required(VERSION 3.12)
set(CMAKE_BUILD_TYPE "Release")
project(FeatureTracker)

set(DEPTHAI_BUILD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../depthai-core/build")
set(VCPKG_LIB "${DEPTHAI_BUILD_DIR}/vcpkg_installed/arm64-linux/lib")

# --- Create imported targets for depthai's transitive deps ---
# These are what depthaiTargets.cmake references but doesn't define.

# Header-only targets (no library file needed)
foreach(_tgt httplib::httplib semver::semver magic_enum::magic_enum
             websocketpp::websocketpp Eigen3::Eigen Backward::Backward)
    if(NOT TARGET ${_tgt})
        add_library(${_tgt} INTERFACE IMPORTED)
    endif()
endforeach()

# Static libraries from vcpkg
macro(add_vcpkg_static _tgt _lib)
    if(NOT TARGET ${_tgt})
        add_library(${_tgt} STATIC IMPORTED)
        set_target_properties(${_tgt} PROPERTIES IMPORTED_LOCATION "${VCPKG_LIB}/${_lib}")
    endif()
endmacro()

add_vcpkg_static(fmt::fmt            libfmt.a)
add_vcpkg_static(yaml-cpp::yaml-cpp  libyaml-cpp.a)
add_vcpkg_static(spdlog::spdlog      libspdlog.a)
add_vcpkg_static(BZip2::BZip2        libbz2.a)
add_vcpkg_static(LibArchive::LibArchive libarchive.a)
add_vcpkg_static(ZLIB::ZLIB          libz.a)
add_vcpkg_static(liblzma::liblzma    liblzma.a)
add_vcpkg_static(lz4::lz4            liblz4.a)
add_vcpkg_static(mp4v2::mp4v2        libmp4v2.a)
add_vcpkg_static(protobuf::libprotobuf libprotobuf.a)
add_vcpkg_static(apriltag::apriltag  libapriltag.a)

# Use system dynamic OpenSSL (libcpr.a was built against system OpenSSL 3.0)
if(NOT TARGET OpenSSL::SSL)
    add_library(OpenSSL::SSL SHARED IMPORTED)
    set_target_properties(OpenSSL::SSL PROPERTIES IMPORTED_LOCATION "/lib/aarch64-linux-gnu/libssl.so.3")
endif()
if(NOT TARGET OpenSSL::Crypto)
    add_library(OpenSSL::Crypto SHARED IMPORTED)
    set_target_properties(OpenSSL::Crypto PROPERTIES IMPORTED_LOCATION "/lib/aarch64-linux-gnu/libcrypto.so.3")
endif()

# cpr was built against system GnuTLS curl, so link system shared lib
if(NOT TARGET CURL::libcurl_static)
    add_library(CURL::libcurl_static SHARED IMPORTED)
    set_target_properties(CURL::libcurl_static PROPERTIES
        IMPORTED_LOCATION "/lib/aarch64-linux-gnu/libcurl-gnutls.so.4")
endif()

add_vcpkg_static(cpr::cpr            libcpr.a)

# dynamic_calibration — a shared lib in the depthai install tree
if(NOT TARGET dynamic_calibration_imported)
    add_library(dynamic_calibration_imported SHARED IMPORTED)
    set_target_properties(dynamic_calibration_imported PROPERTIES
        IMPORTED_LOCATION "${DEPTHAI_BUILD_DIR}/install/lib/libdynamic_calibration.so")
endif()

find_package(depthai CONFIG REQUIRED)
find_package(OpenCV REQUIRED)

# Collect all vcpkg static libs (protobuf needs abseil, etc.)
file(GLOB VCPKG_ALL_STATIC_LIBS "${VCPKG_LIB}/lib*.a")

add_executable(feature_tracker feature_tracker.cpp)
target_link_libraries(feature_tracker
    ${OpenCV_LIBS}
    depthai::core
    -Wl,--no-as-needed
    /lib/aarch64-linux-gnu/libcurl-gnutls.so.4
    /lib/aarch64-linux-gnu/libssl.so.3
    /lib/aarch64-linux-gnu/libcrypto.so.3
    -Wl,--as-needed
    -Wl,--start-group
    ${VCPKG_ALL_STATIC_LIBS}
    -Wl,--end-group
)

add_executable(imu_log imu_log.cpp)
target_link_libraries(imu_log
    depthai::core
    -Wl,--no-as-needed
    /lib/aarch64-linux-gnu/libcurl-gnutls.so.4
    /lib/aarch64-linux-gnu/libssl.so.3
    /lib/aarch64-linux-gnu/libcrypto.so.3
    -Wl,--as-needed
    -Wl,--start-group
    ${VCPKG_ALL_STATIC_LIBS}
    -Wl,--end-group
)

add_executable(imu_axes imu_axes.cpp)
target_link_libraries(imu_axes
    depthai::core
    -Wl,--no-as-needed
    /lib/aarch64-linux-gnu/libcurl-gnutls.so.4
    /lib/aarch64-linux-gnu/libssl.so.3
    /lib/aarch64-linux-gnu/libcrypto.so.3
    -Wl,--as-needed
    -Wl,--start-group
    ${VCPKG_ALL_STATIC_LIBS}
    -Wl,--end-group
)

add_executable(imu_check imu_check.cpp)
target_link_libraries(imu_check
    ${OpenCV_LIBS}
    depthai::core
    # Force-include system shared libs that static vcpkg libs depend on
    -Wl,--no-as-needed
    /lib/aarch64-linux-gnu/libcurl-gnutls.so.4
    /lib/aarch64-linux-gnu/libssl.so.3
    /lib/aarch64-linux-gnu/libcrypto.so.3
    -Wl,--as-needed
    # All vcpkg static libs in a group to resolve circular deps (abseil, etc.)
    -Wl,--start-group
    ${VCPKG_ALL_STATIC_LIBS}
    -Wl,--end-group
)
