cmake_minimum_required(VERSION 3.10)
project(armor_detector)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)
ament_auto_find_build_dependencies()

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_include_directories(${PROJECT_NAME} PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS})

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN rm_auto_aim::ArmorDetectorNode
  EXECUTABLE armor_detector_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_uncrustify
    ament_cmake_cpplint
  )
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest)
  ament_add_gtest(test_node_startup test/test_node_startup.cpp)
  target_link_libraries(test_node_startup ${PROJECT_NAME})

  ament_add_gtest(test_number_cls test/test_number_cls.cpp)
  target_link_libraries(test_number_cls ${PROJECT_NAME} ament_index_cpp::ament_index_cpp)

  ament_add_gtest(test_sticker_detector test/test_sticker_detector.cpp)
  target_link_libraries(test_sticker_detector ${PROJECT_NAME} ament_index_cpp::ament_index_cpp)

  add_executable(test_pnp_yaw_optimizer test/test_pnp_yaw_optimizer.cpp)
  target_compile_options(test_pnp_yaw_optimizer PRIVATE -Wextra)
  target_link_libraries(test_pnp_yaw_optimizer ${PROJECT_NAME})
  add_test(NAME test_pnp_yaw_optimizer COMMAND test_pnp_yaw_optimizer)

  add_executable(test_sticker_pose test/test_sticker_pose.cpp)
  target_compile_options(test_sticker_pose PRIVATE -Wextra)
  target_link_libraries(test_sticker_pose ${PROJECT_NAME})
  add_test(NAME test_sticker_pose COMMAND test_sticker_pose)

endif()

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  model
)
