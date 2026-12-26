cmake_minimum_required(VERSION 3.22)
project(mono_vo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs videoio video features2d calib3d)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(Ceres REQUIRED)

add_library(mono_vo STATIC src/euroc_dataset.cpp src/trajectory_writer.cpp src/feature_tracker.cpp src/parallax.cpp src/two_view.cpp src/initializer.cpp src/track_pair.cpp src/pnp.cpp src/map.cpp src/visual_odometry.cpp src/bundle_adjustment.cpp)
target_include_directories(mono_vo PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(mono_vo PUBLIC ${OpenCV_LIBS} Eigen3::Eigen Ceres::ceres)
target_compile_options(mono_vo PRIVATE -Wall -Wextra -Wpedantic)

add_executable(check_dataset apps/check_dataset.cpp)
target_link_libraries(check_dataset PRIVATE mono_vo)

add_executable(track apps/track.cpp)
target_link_libraries(track PRIVATE mono_vo)

enable_testing()
add_executable(smoke_test tests/smoke_test.cpp)
target_link_libraries(smoke_test PRIVATE mono_vo)
target_compile_options(smoke_test PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME smoke COMMAND smoke_test)

add_executable(dataset_test tests/dataset_test.cpp)
target_link_libraries(dataset_test PRIVATE mono_vo)
add_test(NAME dataset COMMAND dataset_test)

add_executable(trajectory_test tests/trajectory_test.cpp)
target_link_libraries(trajectory_test PRIVATE mono_vo)
add_test(NAME trajectory COMMAND trajectory_test)

# evo 가 설치된 가상환경이 있어야 한다: python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
set(EVAL_PYTHON ${CMAKE_SOURCE_DIR}/.venv/bin/python)
if(EXISTS ${EVAL_PYTHON})
  add_test(NAME evaluate COMMAND ${EVAL_PYTHON} ${CMAKE_SOURCE_DIR}/tests/evaluate_test.py)
  add_test(NAME evaluate_maps COMMAND ${EVAL_PYTHON} ${CMAKE_SOURCE_DIR}/tests/evaluate_maps_test.py)
else()
  message(WARNING "no .venv: evaluate test is skipped (see requirements.txt)")
endif()

add_executable(feature_tracker_test tests/feature_tracker_test.cpp)
target_link_libraries(feature_tracker_test PRIVATE mono_vo)
add_test(NAME feature_tracker COMMAND feature_tracker_test)

add_executable(synthetic_scene_test tests/synthetic_scene_test.cpp)
target_link_libraries(synthetic_scene_test PRIVATE mono_vo)
add_test(NAME synthetic_scene COMMAND synthetic_scene_test)

add_executable(parallax_test tests/parallax_test.cpp)
target_link_libraries(parallax_test PRIVATE mono_vo)
add_test(NAME parallax COMMAND parallax_test)

add_executable(two_view_test tests/two_view_test.cpp)
target_link_libraries(two_view_test PRIVATE mono_vo)
add_test(NAME two_view COMMAND two_view_test)

add_executable(initializer_test tests/initializer_test.cpp)
target_link_libraries(initializer_test PRIVATE mono_vo)
add_test(NAME initializer COMMAND initializer_test)

add_executable(track_pair_test tests/track_pair_test.cpp)
target_link_libraries(track_pair_test PRIVATE mono_vo)
add_test(NAME track_pair COMMAND track_pair_test)

add_executable(init_check apps/init_check.cpp)
target_link_libraries(init_check PRIVATE mono_vo)

add_executable(run_vo apps/run_vo.cpp)
target_link_libraries(run_vo PRIVATE mono_vo)

add_executable(failure_view apps/failure_view.cpp)
target_link_libraries(failure_view PRIVATE mono_vo)

add_executable(track_age_check apps/track_age_check.cpp)
target_link_libraries(track_age_check PRIVATE mono_vo)

add_executable(brightness_check apps/brightness_check.cpp)
target_link_libraries(brightness_check PRIVATE mono_vo)

add_executable(feature_tracker_id_test tests/feature_tracker_id_test.cpp)
target_link_libraries(feature_tracker_id_test PRIVATE mono_vo)
add_test(NAME feature_tracker_id COMMAND feature_tracker_id_test)

add_executable(pnp_test tests/pnp_test.cpp)
target_link_libraries(pnp_test PRIVATE mono_vo)
add_test(NAME pnp COMMAND pnp_test)

add_executable(map_test tests/map_test.cpp)
target_link_libraries(map_test PRIVATE mono_vo)
add_test(NAME map COMMAND map_test)

add_executable(vo_test tests/vo_test.cpp)
target_link_libraries(vo_test PRIVATE mono_vo)
add_test(NAME vo COMMAND vo_test)

add_executable(ceres_test tests/ceres_test.cpp)
target_link_libraries(ceres_test PRIVATE mono_vo)
add_test(NAME ceres COMMAND ceres_test)

add_executable(bundle_adjustment_test tests/bundle_adjustment_test.cpp)
target_link_libraries(bundle_adjustment_test PRIVATE mono_vo)
add_test(NAME bundle_adjustment COMMAND bundle_adjustment_test)
