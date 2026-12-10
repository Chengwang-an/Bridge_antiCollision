cmake_minimum_required(VERSION 3.0)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
#add_compile_options(-std=c++14)
add_compile_options("$<$<CXX_COMPILER_ID:MSVC>:-utf-8>")
project(run_demo)

# 添加编译参数
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O2 -Wall")

add_definitions(-DDEBUG_STRING="")
add_definitions(-DDEBUG_MODE="false")
add_definitions(-DVERSION_NUMBER="2.0.7")

add_definitions(-DBOOST_ASIO_HAS_STD_CHRONO=1)

set(BOOST_ROOT "$ENV{HOME}/local/boost-1.70.0")
set(Boost_NO_SYSTEM_PATHS ON)

find_package(Boost REQUIRED COMPONENTS system)
message(STATUS "Boost version: ${Boost_VERSION}, inc: ${Boost_INCLUDE_DIRS}")
include_directories(${Boost_INCLUDE_DIRS})

# 设置代码构建级别为 Release 方式
set(CMAKE_BUILD_TYPE Release)

# Get the current CPU architecture
set(CPU_ARCH ${CMAKE_SYSTEM_PROCESSOR})

# 包含目录
include_directories(${CMAKE_SOURCE_DIR}/include
                    ${CMAKE_SOURCE_DIR}/about 
                    ${CMAKE_SOURCE_DIR}/utils
                    ${CMAKE_SOURCE_DIR}/log
                    ${CMAKE_SOURCE_DIR}/lidar
                    ${CMAKE_SOURCE_DIR}/lib/plog/include
                    )


# 编译
add_executable(run_demo demo/Demo_UseSDK.cpp lidar/LidarDevice.cpp  utils/PackageList.cpp about/about.cpp log/plog_tools.cpp)

set_target_properties(run_demo PROPERTIES
    BUILD_RPATH "$ENV{HOME}/local/boost-1.70.0/lib"
    INSTALL_RPATH "$ENV{HOME}/local/boost-1.70.0/lib"
)

if(CMAKE_SYSTEM_NAME MATCHES "Windows")
    target_link_libraries(run_demo
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/algo-AMD64.lib
    )
else()
    if(CPU_ARCH STREQUAL "x86_64")
        target_link_libraries(run_demo 
            pthread
            ${CMAKE_CURRENT_SOURCE_DIR}/lib/libalgo-x86_64.a
            ${Boost_LIBRARIES}
        )
    elseif(CPU_ARCH MATCHES "aarch64")
        target_link_libraries(run_demo 
            pthread
            ${CMAKE_CURRENT_SOURCE_DIR}/lib/libalgo-aarch64.a
            ${Boost_LIBRARIES}
        )
    else()
        message(STATUS "Unsupported architecture: ${CPU_ARCH}")
    endif()
endif()
