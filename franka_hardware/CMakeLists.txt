cmake_minimum_required(VERSION 3.5)
project(franka_hardware)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  message(STATUS "Setting build type to 'Release' as none was specified.")
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the type of build." FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(CHECK_TIDY "Adds clang-tidy tests" OFF)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(franka_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Franka 0.19.0 REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(realtime_tools REQUIRED)

set(_franka_hw_if_lib "")
if(TARGET hardware_interface::hardware_interface)
  foreach(_cfg RELEASE RELWITHDEBINFO DEBUG NOCONFIG "")
    if(_cfg STREQUAL "")
      set(_prop IMPORTED_LOCATION)
    else()
      set(_prop "IMPORTED_LOCATION_${_cfg}")
    endif()
    get_target_property(_candidate hardware_interface::hardware_interface ${_prop})
    if(_candidate AND EXISTS "${_candidate}")
      set(_franka_hw_if_lib "${_candidate}")
      break()
    endif()
  endforeach()
endif()
if(NOT _franka_hw_if_lib)
  find_library(_franka_hw_if_lib_found
    NAMES hardware_interface
    HINTS "${hardware_interface_DIR}/../../../lib"
    NO_DEFAULT_PATH
  )
  if(_franka_hw_if_lib_found)
    set(_franka_hw_if_lib "${_franka_hw_if_lib_found}")
  endif()
endif()

set(_franka_hw_if_self_paced_hits "")
if(_franka_hw_if_lib AND EXISTS "${_franka_hw_if_lib}")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_franka_hw_if_lib}")
  file(STRINGS "${_franka_hw_if_lib}" _franka_hw_if_self_paced_hits
    REGEX "self_paced"
    LIMIT_COUNT 1
  )
endif()

if(realtime_tools_VERSION VERSION_GREATER_EQUAL "3.15.0" AND _franka_hw_if_self_paced_hits)
  set(FRANKA_DEFAULT_ASYNC_SCHEDULING_POLICY "self_paced")
else()
  set(FRANKA_DEFAULT_ASYNC_SCHEDULING_POLICY "detached")
  message(WARNING
    "realtime_tools >= 3.15.0 and a hardware_interface built against it were not detected "
    "(found realtime_tools ${realtime_tools_VERSION}, lib=${_franka_hw_if_lib}). "
    "Defaulting async ros2_control scheduling_policy to 'detached'. "
    "For 'self_paced' async scheduling on real hardware, run "
    "'vcs import src < src/dependency.repos --recursive' and rebuild."
  )
endif()

file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/async_scheduling_defaults.yaml"
  "default_async_scheduling_policy: \"${FRANKA_DEFAULT_ASYNC_SCHEDULING_POLICY}\"\n"
)

add_library(franka_hardware SHARED
        src/franka_action_server.cpp
        src/franka_executor.cpp
        src/franka_hardware_interface.cpp
        src/franka_param_service_server.cpp
        src/robot.cpp
        src/ros_libfranka_logger.cpp
        src/actions_helper/ptp_motion_handler.cpp
)

target_include_directories(
        franka_hardware
        PRIVATE
        include
)

target_compile_definitions(franka_hardware PRIVATE NON_POLLING)

ament_target_dependencies(
        franka_hardware
        hardware_interface
        Franka
        pluginlib
        rclcpp
        rclcpp_action
        franka_msgs
        realtime_tools
)

pluginlib_export_plugin_description_file(hardware_interface franka_hardware.xml)


install(
        TARGETS franka_hardware
        DESTINATION lib
)
install(
        DIRECTORY include/
        DESTINATION include
)
install(
        DIRECTORY ros2_control/
        DESTINATION share/${PROJECT_NAME}/ros2_control
)
install(
        FILES "${CMAKE_CURRENT_BINARY_DIR}/async_scheduling_defaults.yaml"
        DESTINATION share/${PROJECT_NAME}/ros2_control
)

if(BUILD_TESTING)
    find_package(ament_cmake_clang_format REQUIRED)
    find_package(ament_cmake_copyright REQUIRED)
    find_package(ament_cmake_cppcheck REQUIRED)
    find_package(ament_cmake_flake8 REQUIRED)
    find_package(ament_cmake_lint_cmake REQUIRED)
    find_package(ament_cmake_pep257 REQUIRED)
    find_package(ament_cmake_xmllint REQUIRED)

    set(CPP_DIRECTORIES src include)
    ament_clang_format(CONFIG_FILE ../.clang-format ${CPP_DIRECTORIES})
    ament_copyright(${CPP_DIRECTORIES} package.xml)
    ament_cppcheck(${CPP_DIRECTORIES})
    ament_lint_cmake(CMakeLists.txt)
    ament_flake8()
    ament_pep257()
    ament_xmllint()

    add_subdirectory(test)

    if(CHECK_TIDY)
        find_package(ament_cmake_clang_tidy REQUIRED)
        # Get scripts directory from franka_ros2 package
        get_filename_component(SCRIPTS_DIR "${CMAKE_SOURCE_DIR}/../franka_ros2/scripts" ABSOLUTE)
        set(CLANG_TIDY_TEST "${SCRIPTS_DIR}/.run_clang_tidy_filtered.sh")
        get_filename_component(SRC_DIR "${CMAKE_SOURCE_DIR}/.." ABSOLUTE)
        set(CLANG_TIDY_CONFIG "${SRC_DIR}/.clang-tidy")
        # Use wrapper script to filter compile_commands.json before clang-tidy
        add_test(NAME clang_tidy
            COMMAND bash "${CLANG_TIDY_TEST}" "${CMAKE_BINARY_DIR}" --jobs 6 --config "${CLANG_TIDY_CONFIG}"
            WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        )
    endif()
endif()

ament_export_include_directories(
        include
)

ament_export_libraries(
        franka_hardware
)
ament_export_dependencies(
        hardware_interface
        pluginlib
        rclcpp
        realtime_tools
)
ament_package()
