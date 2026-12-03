# =============================================================================
# Step 2：A 区循迹 + 障碍物颜色/距离 + 绕行回线
#
# 使用 OpenCV；并内置一份 CSerialPort + SerialLink（来自 Step8），
# 公共头文件放 include/，实现放 src/，第三方库放 third_party/。
# 需要串口通信时直接 #include "serial_link.hpp" 即可。
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(Step2_ZoneA LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(OpenCV 4 REQUIRED)
find_package(Threads REQUIRED)

# 内置 CSerialPort：静态链接，关闭示例/测试/C 绑定/文档。
set(BUILD_SHARED_LIBS OFF CACHE BOOL "Force static linking" FORCE)
set(CSERIALPORT_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(CSERIALPORT_BUILD_TEST OFF CACHE BOOL "" FORCE)
set(CSERIALPORT_BUILD_BINDING_C OFF CACHE BOOL "" FORCE)
set(CSERIALPORT_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(CSERIALPORT_ENABLE_NATIVE_SYNC OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/CSerialPort)

add_executable(step2
  src/main.cpp
  src/protocol.cpp
  src/serial_link.cpp
  src/obstacle.cpp
  src/area_state_machine.cpp
)
target_include_directories(step2 PRIVATE
  ${OpenCV_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/CSerialPort/include
)
target_compile_definitions(step2 PRIVATE
  STEP2_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)
target_link_libraries(step2 PRIVATE
  ${OpenCV_LIBS}
  libcserialport
  Threads::Threads
)

enable_testing()
add_test(NAME step2_selftest COMMAND step2 --self-test)
