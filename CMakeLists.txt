#======================================================================================================================
# CMakeLists.txt - xavsplus-nosimd (AVS+ 编码器, 纯 C 分支)
#
# 本目录是 xavsplus 的无 SIMD 源码分支:
#   - 不含 encoder/simd/ 内核源文件
#   - 不注入 -msse4.1 / -mavx2, 目标代码为 x86-64 基线
#   - 公开 API 与含 SIMD 分支一致 (include/xavsplus.h)
#
# 构建:
#   cmake -S . -B build -G Ninja
#   cmake --build build
#
# 产物:
#   build/xavsplus.exe      编码器
#   build/gen_test_yuv.exe  测试 YUV 生成
#   build/psnr_yuv.exe      PSNR 计算
#   build/check_test.exe    闭环判定
#
# 编译契约: -O2 -Wall -Wextra, 0 错误 0 警告; 与 SIMD 分支逐比特一致。
#======================================================================================================================
cmake_minimum_required(VERSION 3.16)
project(xavsplus C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "构建类型" FORCE)
endif()

# 统一优化级别: 基准为 -O2 (性能/回归口径一致)
# -flto -flto-partition=one: 并行 LTRANS (仅影响构建速度, 不改变代码生成语义)
set(CMAKE_C_FLAGS_RELEASE "-O2 -DNDEBUG -flto -flto-partition=one")

# 链接期优化: 打通 TU 边界 (熵编码 AEC 每 bin 一次跨文件调用, 内联后省函数调用开销)
# 不改变数值语义 (未启用 fast-math), 位精确性由 MD5 锚点守护
include(CheckIPOSupported)
check_ipo_supported(RESULT XAVSPLUS_IPO_OK OUTPUT XAVSPLUS_IPO_MSG LANGUAGES C)
if(XAVSPLUS_IPO_OK)
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
else()
    message(STATUS "IPO/LTO 不可用: ${XAVSPLUS_IPO_MSG}")
endif()

#======================================================================================================================
# 核心库 (全部编码器模块, 仅 C 实现)
#======================================================================================================================
file(GLOB XAVSPLUS_COMMON_SOURCES  ${CMAKE_CURRENT_SOURCE_DIR}/encoder/common/*.c)
file(GLOB XAVSPLUS_ENCODER_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/encoder/encoder/*.c)

add_library(xavsplus_core STATIC
    ${XAVSPLUS_COMMON_SOURCES}
    ${XAVSPLUS_ENCODER_SOURCES}
)

# 对外只包含 include/ (xavsplus.h); encoder/ 下的内部头不暴露给库的使用者
target_include_directories(xavsplus_core
    PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/encoder
)

# 固定关闭 SIMD 开关; 任何残留的条件分支均走 C 实现
target_compile_definitions(xavsplus_core PUBLIC XAVSPLUS_HAVE_SIMD=0 XAVSPLUS_HAVE_AVX2=0)
target_compile_options(xavsplus_core PRIVATE -Wall -Wextra)

#======================================================================================================================
# 主程序
#======================================================================================================================
find_package(Threads REQUIRED)

add_executable(xavsplus example/main.c)
target_link_libraries(xavsplus PRIVATE xavsplus_core Threads::Threads)
target_compile_options(xavsplus PRIVATE -Wall -Wextra)

#======================================================================================================================
# 工具 (各自独立 main)
#======================================================================================================================
foreach(tool gen_test_yuv psnr_yuv check_test)
    add_executable(${tool} tools/${tool}.c)
    target_compile_options(${tool} PRIVATE -O2 -Wall -Wextra)
endforeach()

#======================================================================================================================
# 安装: 对外只分发静态库与 include/xavsplus.h
#======================================================================================================================
include(GNUInstallDirs)
install(TARGETS xavsplus_core ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(TARGETS xavsplus RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(FILES include/xavsplus.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
