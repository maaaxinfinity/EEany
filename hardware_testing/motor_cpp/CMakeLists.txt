cmake_minimum_required(VERSION 3.10)
project(HaitaiMotor VERSION 1.0)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 设置输出目录
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

# 添加包含目录 - 确保能找到头文件
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

# 构建海泰电机库
add_library(haitai_motor SHARED include/haitai_motor.cpp)

# 链接必要的系统库
target_link_libraries(haitai_motor pthread)

# 添加预处理器定义，解决静态常量成员链接错误
target_compile_definitions(haitai_motor PRIVATE 
    HAITAI_MOTOR_IMPLEMENTATION
)

# 查找 src 目录下的所有示例程序
file(GLOB EXAMPLE_SOURCES "src/*.cpp")
foreach(EXAMPLE_SOURCE ${EXAMPLE_SOURCES})
    get_filename_component(EXAMPLE_NAME ${EXAMPLE_SOURCE} NAME_WE)
    
    # 构建示例程序
    add_executable(${EXAMPLE_NAME} ${EXAMPLE_SOURCE})
    
    # 确保示例程序能找到头文件
    target_include_directories(${EXAMPLE_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    
    # 链接到海泰电机库
    target_link_libraries(${EXAMPLE_NAME} haitai_motor)
endforeach()

message(STATUS "找到示例文件: ${EXAMPLE_SOURCES}")
message(STATUS "正在构建HaitaiMotor库...")
