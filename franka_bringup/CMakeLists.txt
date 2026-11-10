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

  if(NOT ROBOT_IP)
    set(ROBOT_IP "172.16.0.1")
    message(STATUS "ROBOT_IP not defined, defaulting to ${ROBOT_IP}...")
  endif()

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

  # Every hardware test case launches the full stack on the real robot, so the hardware
  # tests need far more time than the fake hardware tests.
  set(HARDWARE_LAUNCH_TEST_TIMEOUT 1200)

  # Register every hardware test case as its own ctest test, so that a failed case can be
  # retried individually via 'ctest --repeat until-pass' (see run_hardware_tests.sh). The
  # case lists are shared with the test files via the stdlib-only module
  # franka_bringup.testing.hardware_test_cases. Each example-suite ctest test pairs its case
  # with the preceding move_to_start run (FRANKA_HW_TEST_CASES), which re-establishes the
  # start pose the case relies on; generic-suite cases run move_to_start internally.
  function(add_hardware_case_tests suite test_file)
    execute_process(
      COMMAND ${CMAKE_COMMAND} -E env "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}"
              python3 -m franka_bringup.testing.hardware_test_cases --list ${suite}
      OUTPUT_VARIABLE case_list
      RESULT_VARIABLE case_list_result
    )
    if(NOT case_list_result EQUAL 0)
      message(FATAL_ERROR "Failed to list the ${suite} hardware test cases")
    endif()
    string(REPLACE "\n" ";" case_list "${case_list}")
    foreach(line IN LISTS case_list)
      if(line MATCHES "^([^|]+)\\|(.*)$")
        set(case_test_name "${CMAKE_MATCH_1}")
        set(case_selection "${CMAKE_MATCH_2}")
        add_ros_isolated_launch_test(${test_file} "robot_ip:=${ROBOT_IP}"
          TARGET "${case_test_name}" TIMEOUT ${HARDWARE_LAUNCH_TEST_TIMEOUT})
        set_tests_properties("${case_test_name}" PROPERTIES
          ENVIRONMENT "FRANKA_HW_TEST_CASES=${case_selection}")
      endif()
    endforeach()
  endfunction()

  add_hardware_case_tests(example test/test_hardware_example_controllers.py)
  add_hardware_case_tests(generic test/test_hardware_generic_controller.py)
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
  ament_add_pytest_test(test_controller_test_utils test/test_controller_test_utils.py)
  ament_add_pytest_test(test_tmr_sensor_description_consistency
    test/test_tmr_sensor_description_consistency.py)

  install(
    DIRECTORY test
    DESTINATION share/${PROJECT_NAME}
  )
endif()

ament_package()
