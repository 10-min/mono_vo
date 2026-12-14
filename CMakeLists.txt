cmake_minimum_required(VERSION 3.22)
project(mono_vo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs video features2d calib3d)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)

# 소스가 생기면 src/*.cpp 를 여기에 추가한다.
add_library(mono_vo INTERFACE)
target_include_directories(mono_vo INTERFACE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(mono_vo INTERFACE ${OpenCV_LIBS} Eigen3::Eigen)

enable_testing()
add_executable(smoke_test tests/smoke_test.cpp)
target_link_libraries(smoke_test PRIVATE mono_vo)
target_compile_options(smoke_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME smoke COMMAND smoke_test)
