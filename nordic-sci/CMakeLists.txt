cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(yacht_sci)
target_sources(app PRIVATE src/main.c src/orientation.c src/usb_rx.c src/magnetometer.c
                           drivers/bmm350/bmm350.c)
target_include_directories(app PRIVATE drivers/bmm350)
execute_process(COMMAND git rev-parse --short=8 HEAD
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                OUTPUT_VARIABLE trainer_build_id OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET)
if(NOT trainer_build_id MATCHES "^[0-9a-f]+$")
  set(trainer_build_id 0)
endif()
target_compile_definitions(app PRIVATE TRAINER_BUILD_ID=0x${trainer_build_id})

set(YACHT_MAG_CALIBRATION "" CACHE FILEPATH "Calibration header for this YACHT")
if(YACHT_MAG_CALIBRATION)
  get_filename_component(calibration_path "${YACHT_MAG_CALIBRATION}" ABSOLUTE
                         BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
  configure_file("${calibration_path}" "${CMAKE_CURRENT_BINARY_DIR}/yacht_mag_calibration.h" COPYONLY)
  target_include_directories(app PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
  target_compile_definitions(app PRIVATE YACHT_MAG_CALIBRATED)
endif()

option(YACHT_MAG_STEP_TEST "Enable USB-only compass recovery test" OFF)
if(YACHT_MAG_STEP_TEST)
  if(NOT YACHT_MAG_CALIBRATION)
    message(FATAL_ERROR "YACHT_MAG_STEP_TEST requires YACHT_MAG_CALIBRATION")
  endif()
  target_compile_definitions(app PRIVATE YACHT_MAG_STEP_TEST)
endif()

option(YACHT_MOTION_TRACE "Enable USB sensor contribution trace" OFF)
if(YACHT_MOTION_TRACE)
  if(NOT YACHT_MAG_CALIBRATION)
    message(FATAL_ERROR "YACHT_MOTION_TRACE requires YACHT_MAG_CALIBRATION")
  endif()
  target_compile_definitions(app PRIVATE YACHT_MOTION_TRACE)
endif()

set(YACHT_HEAD_MOUNT_CALIBRATION "" CACHE FILEPATH "Pitch and roll alignment for these goggles")
if(YACHT_HEAD_MOUNT_CALIBRATION)
  get_filename_component(head_mount_path "${YACHT_HEAD_MOUNT_CALIBRATION}" ABSOLUTE
                         BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
  configure_file("${head_mount_path}" "${CMAKE_CURRENT_BINARY_DIR}/yacht_head_mount.h" COPYONLY)
  target_include_directories(app PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
  target_compile_definitions(app PRIVATE YACHT_HEAD_MOUNT_CALIBRATED)
endif()
