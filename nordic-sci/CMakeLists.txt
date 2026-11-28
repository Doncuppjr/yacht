cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(yacht_sci)
target_sources(app PRIVATE src/main.c src/orientation.c src/usb_rx.c)
execute_process(COMMAND git rev-parse --short=8 HEAD
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                OUTPUT_VARIABLE trainer_build_id OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET)
if(NOT trainer_build_id MATCHES "^[0-9a-f]+$")
  set(trainer_build_id 0)
endif()
target_compile_definitions(app PRIVATE TRAINER_BUILD_ID=0x${trainer_build_id})
