cmake_minimum_required(VERSION 3.5)
project(PlutoSDR CXX)

set(CMAKE_BUILD_TYPE Debug)

# Опция для включения или отключения установки зависимостей
option(INSTALL_DEPS "Установить зависимости" ON)
option(PLUTO_TIMESTAMP "Build pluto with timestamp" ON)

# RF frontend driver
find_package(SoapySDR REQUIRED)

add_executable(main main.cpp radio.cpp udp.cpp packet.cpp)
target_link_libraries(main ${SoapySDR_LIBRARIES})