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

add_library(mono_vo STATIC src/euroc_dataset.cpp)
target_include_directories(mono_vo PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(mono_vo PUBLIC ${OpenCV_LIBS} Eigen3::Eigen)
target_compile_options(mono_vo PRIVATE -Wall -Wextra -Wpedantic)

add_executable(check_dataset apps/check_dataset.cpp)
target_link_libraries(check_dataset PRIVATE mono_vo)

enable_testing()
add_executable(smoke_test tests/smoke_test.cpp)
target_link_libraries(smoke_test PRIVATE mono_vo)
target_compile_options(smoke_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME smoke COMMAND smoke_test)

add_executable(dataset_test tests/dataset_test.cpp)
target_link_libraries(dataset_test PRIVATE mono_vo)
add_test(NAME dataset COMMAND dataset_test)
