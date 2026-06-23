cmake_minimum_required(VERSION 3.1)

project(modbuspp LANGUAGES CXX)

# ============================================================
# C++ 标准
# ============================================================

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ============================================================
# 编译参数
# ============================================================

if(WIN32)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall")
else()
    # 如果不想因为 warning 编译失败，不使用 -Werror
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall")
    # set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Werror")
endif()

# ============================================================
# 安装头文件
# ============================================================

install(FILES
    "modbus.h"
    DESTINATION
    include/modbuspp
)

# ============================================================
# 线程库
# ============================================================

find_package(Threads REQUIRED)

# ============================================================
# 公共链接库
# ============================================================

set(PROJECT_LIBRARIES "")

if(WIN32)
    list(APPEND PROJECT_LIBRARIES ws2_32)
endif()

list(APPEND PROJECT_LIBRARIES Threads::Threads)

# ============================================================
# 公共配置函数
# ============================================================

function(config_modbuspp_target target_name)
    target_compile_definitions(${target_name}
        PUBLIC
            ENABLE_MODBUSPP_LOGGING
    )

    target_include_directories(${target_name}
        PUBLIC
            ${CMAKE_CURRENT_SOURCE_DIR}
    )

    target_link_libraries(${target_name}
        PRIVATE
            ${PROJECT_LIBRARIES}
    )
endfunction()

# ============================================================
# 原始 example 程序
# ============================================================

add_executable(modbuspp_example
    example/example.cpp
)

config_modbuspp_target(modbuspp_example)

# ============================================================
# 新增：向寄存器 2 写入 1 的程序
# ============================================================

add_executable(write_reg2
    example/write_reg2.cpp
)

config_modbuspp_target(write_reg2)