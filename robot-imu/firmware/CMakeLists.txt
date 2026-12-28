# Build commands: see README.md
cmake_minimum_required(VERSION 3.20)
project(robot_imu C CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
include(FetchContent)
set(FETCHCONTENT_QUIET OFF)
FetchContent_Declare(cmsis_device GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-device-g4 GIT_TAG 025330caaa70b6c92d62e8a1dc4a83942441abb4 SOURCE_SUBDIR none)
FetchContent_Declare(cmsis_core GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-core GIT_TAG 1f0cb46299afcb71934d25ce1763915d407c2a5b SOURCE_SUBDIR none)
FetchContent_Declare(tinyusb GIT_REPOSITORY https://github.com/hathach/tinyusb GIT_TAG 0a146eeb213a9b4828fd267f7e36674764c78c21 SOURCE_SUBDIR none)
FetchContent_MakeAvailable(cmsis_device cmsis_core tinyusb)

add_library(tinyusb STATIC
  ${tinyusb_SOURCE_DIR}/src/tusb.c
  ${tinyusb_SOURCE_DIR}/src/common/tusb_fifo.c
  ${tinyusb_SOURCE_DIR}/src/device/usbd.c
  ${tinyusb_SOURCE_DIR}/src/class/cdc/cdc_device.c
  ${tinyusb_SOURCE_DIR}/src/portable/st/stm32_fsdev/dcd_stm32_fsdev.c
  ${tinyusb_SOURCE_DIR}/src/portable/st/stm32_fsdev/fsdev_common.c)
target_compile_definitions(tinyusb PUBLIC STM32G431xx)
target_include_directories(tinyusb SYSTEM PUBLIC
  ${tinyusb_SOURCE_DIR}/src ${cmsis_device_SOURCE_DIR}/Include ${cmsis_core_SOURCE_DIR}/CMSIS/Core/Include)
target_include_directories(tinyusb PUBLIC src)

add_executable(robot_imu src/main.cpp src/board.cpp src/startup.cpp src/usb_descriptors.c)
target_include_directories(robot_imu PRIVATE ../core/include)
target_compile_features(robot_imu PRIVATE cxx_std_20)
target_compile_options(robot_imu PRIVATE -Wall -Wextra $<$<COMPILE_LANGUAGE:CXX>:-Wdouble-promotion -Wno-missing-field-initializers -Wno-volatile>)
target_link_libraries(robot_imu PRIVATE tinyusb)
set(LD ${CMAKE_CURRENT_SOURCE_DIR}/src/stm32g431cb.ld)
target_link_options(robot_imu PRIVATE -T${LD} -Wl,--print-memory-usage)
set_target_properties(robot_imu PROPERTIES SUFFIX .elf LINK_DEPENDS ${LD})
add_custom_command(TARGET robot_imu POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:robot_imu> robot_imu.bin)
