cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/firmware/main")
set(SDKCONFIG "${CMAKE_CURRENT_LIST_DIR}/firmware/sdkconfig")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/firmware/sdkconfig.defaults")
include("${CMAKE_CURRENT_LIST_DIR}/cmake/esp_idf.cmake")

project(mini_quadcopter)
