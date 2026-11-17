cmake_minimum_required(VERSION 3.5)

# Suppress CMP0002 warning
option(CHECK_TIDY "Enable clang-tidy checks" OFF)
option(CMAKE_EXPORT_COMPILE_COMMANDS "Enable compile commands export" OFF)

project(franka_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  ament_lint_auto_find_test_dependencies()

  function(add_ros_isolated_launch_test path)
    cmake_parse_arguments(LAUNCH_TEST "" "TARGET;TIMEOUT" "" ${ARGN})
    if(NOT LAUNCH_TEST_TIMEOUT)
      set(LAUNCH_TEST_TIMEOUT 500)
    endif()
    if(LAUNCH_TEST_TARGET)
      set(TARGET_ARGUMENT TARGET "${LAUNCH_TEST_TARGET}")
    endif()
    set(RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
    if(LAUNCH_TEST_UNPARSED_ARGUMENTS)
      add_launch_test("${path}" RUNNER "${RUNNER}" ${TARGET_ARGUMENT}
        ARGS ${LAUNCH_TEST_UNPARSED_ARGUMENTS} TIMEOUT ${LAUNCH_TEST_TIMEOUT})
    else()
      add_launch_test("${path}" RUNNER "${RUNNER}" ${TARGET_ARGUMENT}
        TIMEOUT ${LAUNCH_TEST_TIMEOUT})
    endif()
  endfunction()

  add_ros_isolated_launch_test(test/test_controller_activation_order.py)
  add_ros_isolated_launch_test(test/test_deactivate_write_hardware.py)
  add_ros_isolated_launch_test(test/test_fake_hardware_controllers.py)
  add_ros_isolated_launch_test(test/test_fake_hardware_fr3_duo.py)
  add_ros_isolated_launch_test(test/test_fake_hardware_mobile_fr3_duo.py)
  add_ros_isolated_launch_test(test/test_fake_hardware_tmr.py)
  add_ros_isolated_launch_test(test/test_teleop_plumbing.py)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_franka_arm_interfaces test/test_franka_arm_interfaces.py)
  ament_add_pytest_test(test_fr3_duo_interfaces test/test_fr3_duo_interfaces.py)
  ament_add_pytest_test(test_mobile_fr3_duo_interfaces test/test_mobile_fr3_duo_interfaces.py)
  ament_add_pytest_test(test_gazebo_wrapper_expansion test/test_gazebo_wrapper_expansion.py)
  ament_add_pytest_test(test_launch_file_parsing test/test_launch_file_parsing.py)
  ament_add_pytest_test(test_tmr_sensor_description_consistency
    test/test_tmr_sensor_description_consistency.py)

  install(
    DIRECTORY test
    DESTINATION share/${PROJECT_NAME}
  )
endif()

ament_package()
