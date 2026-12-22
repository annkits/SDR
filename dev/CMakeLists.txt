cmake_minimum_required(VERSION 3.5)
project(PlutoSDR CXX)

set(CMAKE_BUILD_TYPE Debug)

# Опция для включения или отключения установки зависимостей
option(INSTALL_DEPS "Установить зависимости" ON)
option(PLUTO_TIMESTAMP "Build pluto with timestamp" ON)

# RF frontend driver
find_package(SoapySDR REQUIRED)

add_executable(main src/main.cpp src/radio.cpp src/udp.cpp src/packet.cpp)
target_include_directories(main PRIVATE include)
target_link_libraries(main ${SoapySDR_LIBRARIES})