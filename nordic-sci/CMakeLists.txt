cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(yacht_sci)
target_sources(app PRIVATE src/main.c src/orientation.c src/usb_rx.c)
