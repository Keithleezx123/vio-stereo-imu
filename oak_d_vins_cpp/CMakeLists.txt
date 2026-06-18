cmake_minimum_required(VERSION 3.12)
set(CMAKE_BUILD_TYPE "Release")
project(FeatureTracker)

set(DEPTHAI_BUILD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../depthai-core/build")

# Auto-detect the vcpkg triplet directory (x64-linux, arm64-linux, etc.)
file(GLOB _vcpkg_triplet_dirs LIST_DIRECTORIES true "${DEPTHAI_BUILD_DIR}/vcpkg_installed/*")
foreach(_d ${_vcpkg_triplet_dirs})
    if(NOT "${_d}" MATCHES "/vcpkg$")
        set(VCPKG_LIB "${_d}/lib")
        break()
    endif()
endforeach()
message(STATUS "vcpkg lib dir: ${VCPKG_LIB}")

# Expose depthai's bundled deps (nlohmann_json, etc.) to find_package
list(APPEND CMAKE_PREFIX_PATH "${DEPTHAI_BUILD_DIR}/install/share/cmake"
                               "${DEPTHAI_BUILD_DIR}/install")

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

# Locate system shared libs using the multiarch path (works on x86_64 and aarch64).
# We search for the versioned soname directly because the -dev symlink (libssl.so)
# may not be installed.
set(_syslib_dir "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}")
foreach(_lib ssl.so.3 ssl.so)
    if(EXISTS "${_syslib_dir}/lib${_lib}")
        set(SYS_SSL_LIB "${_syslib_dir}/lib${_lib}")
        break()
    endif()
endforeach()
foreach(_lib crypto.so.3 crypto.so)
    if(EXISTS "${_syslib_dir}/lib${_lib}")
        set(SYS_CRYPTO_LIB "${_syslib_dir}/lib${_lib}")
        break()
    endif()
endforeach()
foreach(_lib curl-gnutls.so.4 curl-gnutls.so curl.so.4 curl.so)
    if(EXISTS "${_syslib_dir}/lib${_lib}")
        set(SYS_CURL_LIB "${_syslib_dir}/lib${_lib}")
        break()
    endif()
endforeach()
foreach(_var SYS_SSL_LIB SYS_CRYPTO_LIB SYS_CURL_LIB)
    if(NOT ${_var})
        message(FATAL_ERROR "${_var} not found under ${_syslib_dir}")
    endif()
    message(STATUS "${_var}: ${${_var}}")
endforeach()

if(NOT TARGET OpenSSL::SSL)
    add_library(OpenSSL::SSL SHARED IMPORTED)
    set_target_properties(OpenSSL::SSL PROPERTIES IMPORTED_LOCATION "${SYS_SSL_LIB}")
endif()
if(NOT TARGET OpenSSL::Crypto)
    add_library(OpenSSL::Crypto SHARED IMPORTED)
    set_target_properties(OpenSSL::Crypto PROPERTIES IMPORTED_LOCATION "${SYS_CRYPTO_LIB}")
endif()

# cpr was built against system GnuTLS curl, so link system shared lib
if(NOT TARGET CURL::libcurl_static)
    add_library(CURL::libcurl_static SHARED IMPORTED)
    set_target_properties(CURL::libcurl_static PROPERTIES IMPORTED_LOCATION "${SYS_CURL_LIB}")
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

# System shared libs referenced by the vcpkg static libs
set(SYS_SHARED_LIBS
    -Wl,--no-as-needed
    ${SYS_CURL_LIB}
    ${SYS_SSL_LIB}
    ${SYS_CRYPTO_LIB}
    -Wl,--as-needed
)

add_executable(feature_tracker feature_tracker.cpp)
target_link_libraries(feature_tracker
    ${OpenCV_LIBS}
    depthai::core
    ${SYS_SHARED_LIBS}
    -Wl,--start-group
    ${VCPKG_ALL_STATIC_LIBS}
    -Wl,--end-group
)

add_executable(imu_log imu_log.cpp)
target_link_libraries(imu_log
    depthai::core
    ${SYS_SHARED_LIBS}
    -Wl,--start-group
    ${VCPKG_ALL_STATIC_LIBS}
    -Wl,--end-group
)

add_executable(imu_axes imu_axes.cpp)
target_link_libraries(imu_axes
    depthai::core
    ${SYS_SHARED_LIBS}
    -Wl,--start-group
    ${VCPKG_ALL_STATIC_LIBS}
    -Wl,--end-group
)

add_executable(imu_check imu_check.cpp)
target_link_libraries(imu_check
    ${OpenCV_LIBS}
    depthai::core
    ${SYS_SHARED_LIBS}
    -Wl,--start-group
    ${VCPKG_ALL_STATIC_LIBS}
    -Wl,--end-group
)
