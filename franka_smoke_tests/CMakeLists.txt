cmake_minimum_required(VERSION 3.5)

option(CHECK_TIDY "Enable clang-tidy checks" OFF)
option(CMAKE_EXPORT_COMPILE_COMMANDS "Enable compile commands export" OFF)

project(franka_smoke_tests)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

if(NOT ROBOT_IP)
  set(ROBOT_IP "172.16.0.1")
  message(STATUS "ROBOT_IP not defined, defaulting to ${ROBOT_IP}...")
endif()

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

  set(HARDWARE_LAUNCH_TEST_TIMEOUT 1800)
  set(GAZEBO_FR3_LAUNCH_TEST_TIMEOUT 600)
  set(GAZEBO_DUO_LAUNCH_TEST_TIMEOUT 300)

  add_ros_isolated_launch_test(test/test_hardware_controllers.py "robot_ip:=${ROBOT_IP}"
    TIMEOUT ${HARDWARE_LAUNCH_TEST_TIMEOUT})

  # test_hardware_fr3_duo.py and test_hardware_mobile_fr3_duo.py can also be
  # invoked with use_gazebo:=false and "robot_ips:=[...]" when a dual-arm or
  # MFR3Duo bench is connected.
  add_ros_isolated_launch_test(test/test_hardware_controllers.py
    TARGET test_gazebo_fr3_controllers "use_gazebo:=true"
    TIMEOUT ${GAZEBO_FR3_LAUNCH_TEST_TIMEOUT})
  add_ros_isolated_launch_test(test/test_hardware_fr3_duo.py
    TARGET test_gazebo_fr3_duo_controllers "use_gazebo:=true"
    TIMEOUT ${GAZEBO_DUO_LAUNCH_TEST_TIMEOUT})
  add_ros_isolated_launch_test(test/test_hardware_mobile_fr3_duo.py
    TARGET test_gazebo_mobile_fr3_duo_controllers "use_gazebo:=true"
    TIMEOUT ${GAZEBO_DUO_LAUNCH_TEST_TIMEOUT})

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_controller_lifecycle_utils test/test_controller_lifecycle_utils.py)
  ament_add_pytest_test(
    test_controller_switching_utils test/test_controller_switching_utils.py)
  ament_add_pytest_test(
    test_motion_test_utils test/test_motion_test_utils.py)

  install(
    DIRECTORY test
    DESTINATION share/${PROJECT_NAME}
  )
endif()

ament_package()
