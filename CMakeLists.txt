cmake_minimum_required(VERSION 3.8)
project(force_dimension)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# *****************************************************************************
# Find standard dependencies.
# *****************************************************************************

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(force_dimension_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)

# *****************************************************************************
# Find the Force Dimension SDK dependency.
# *****************************************************************************

# Add the current directory to CMAKE_PREFIX_PATH so CMake can find the config file
list(APPEND CMAKE_PREFIX_PATH "${CMAKE_CURRENT_SOURCE_DIR}")

# Ensure that the Force Dimension SDK can be found, if the environmental
# variable is set.
if(DEFINED ENV{ForceDimensionSDK_DIR})
    set(ForceDimensionSDK_DIR $ENV{ForceDimensionSDK_DIR})
else()
    set(ForceDimensionSDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
endif()

# Find the SDK.
find_package(ForceDimensionSDK REQUIRED)

# DRD exports the DHD API too; loading both shared libraries introduces two
# SDK implementations into one process. Match the SDK's own -ldrd examples.
if(UNIX)
  find_library(FORCE_DIMENSION_DRD_LIBRARY NAMES drd
    HINTS "${ForceDimensionSDK_DIR}/lib/release/lin-${CMAKE_SYSTEM_PROCESSOR}-gcc"
    REQUIRED)
  set(ForceDimensionSDK_LIBRARIES "${FORCE_DIMENSION_DRD_LIBRARY}")
endif()


# If the import of the Force Dimension SDK failed, then issue a message.
if(NOT ForceDimensionSDK_FOUND)
    message(ERROR "Set Force Dimension SDK base path via the environmental variable ForceDimensionSDK_DIR, or via the argument:  cmake -D ForceDimensionSDK_DIR=/path/to/sdk.")
endif()

# *****************************************************************************
# Add the Force Dimension node dependency.
# *****************************************************************************

add_executable(node src/entry_point.cpp src/node.cpp
                    src/log.cpp src/publish.cpp src/subscribe.cpp
                    src/parameters.cpp src/gravity_compensation.cpp
                    src/forces.cpp src/constraints.cpp)
ament_target_dependencies(node rclcpp geometry_msgs
                          example_interfaces force_dimension_msgs std_srvs std_msgs ForceDimensionSDK)

# Standalone diagnostic: print the wrist joint angle range + current angles so
# the operator can pick the left/right roll lock offsets. No ROS dependency.
add_executable(wrist_range_probe src/wrist_range_probe.cpp)
ament_target_dependencies(wrist_range_probe ForceDimensionSDK)

# *****************************************************************************
# Install.
# *****************************************************************************

install(TARGETS
  node
  wrist_range_probe
  DESTINATION lib/${PROJECT_NAME})

# *****************************************************************************
# Install launch files and config files.
# *****************************************************************************

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

# *****************************************************************************
# Add the Python module dependencies
# *****************************************************************************
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# *****************************************************************************
# Install the Python package.
# *****************************************************************************
ament_python_install_package(${PROJECT_NAME})

# *****************************************************************************
# Install the Python scripts.
# *****************************************************************************
install(PROGRAMS scripts/run_example scripts/echo_synced DESTINATION lib/${PROJECT_NAME})

# *****************************************************************************
# Testing.
# *****************************************************************************

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lever_damping test/test_lever_damping.cpp)
  ament_add_gtest(test_lever_circle_fit test/test_lever_circle_fit.cpp)
  foreach(test_target test_lever_damping test_lever_circle_fit)
    if(TARGET ${test_target})
      target_include_directories(${test_target} PRIVATE src)
      target_compile_features(${test_target} PRIVATE cxx_std_14)
    endif()
  endforeach()
endif()

# *****************************************************************************
# Finish.
# *****************************************************************************

ament_package()

