cmake_minimum_required(VERSION 3.16)
project(rover_plugin LANGUAGES CXX)
find_package(gz-sim8 REQUIRED)

# Only the FDM plugin is needed. The camera plugins require GStreamer and OpenCV.
add_library(ArduPilotPlugin SHARED
  src/ArduPilotPlugin.cc src/SocketUDP.cc src/Util.cc)
target_include_directories(ArduPilotPlugin PRIVATE include)
target_compile_features(ArduPilotPlugin PRIVATE cxx_std_17)
target_link_libraries(ArduPilotPlugin PRIVATE gz-sim8::gz-sim8)
