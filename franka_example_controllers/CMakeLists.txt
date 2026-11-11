cmake_minimum_required(VERSION 3.5)
project(franka_example_controllers)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    message(STATUS "Setting build type to 'Release' as none was specified.")
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose the type of build." FORCE)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(CHECK_TIDY "Adds clang-tidy tests" OFF)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(franka_msgs REQUIRED)
find_package(franka_semantic_components REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(pinocchio REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(
        ${PROJECT_NAME}
        SHARED
        src/fr3/cartesian_elbow_example_controller.cpp
        src/fr3/cartesian_orientation_example_controller.cpp
        src/fr3/cartesian_pose_example_controller.cpp
        src/fr3/cartesian_velocity_example_controller.cpp
        src/fr3/elbow_example_controller.cpp
        src/fr3_duo/fr3_duo_joint_impedance_example_controller.cpp
        src/fr3/gravity_compensation_example_controller.cpp
        src/fr3/gripper_example_controller.cpp
        src/fr3/joint_impedance_example_controller.cpp
        src/fr3/joint_impedance_with_ik_example_controller.cpp
        src/fr3/joint_position_example_controller.cpp
        src/fr3/joint_velocity_example_controller.cpp
        src/mobile_fr3_duo/mobile_fr3_duo_joint_impedance_example_controller.cpp
        src/fr3/model_example_controller.cpp
        src/fr3/cartesian_impedance_example_controller.cpp
        src/fr3/move_to_start_example_controller.cpp
        src/motion_generator.cpp
)

target_include_directories( ${PROJECT_NAME}
    PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
)


ament_target_dependencies(
        ${PROJECT_NAME}
        controller_interface
        franka_msgs
        franka_semantic_components
        hardware_interface
        moveit_core
        moveit_msgs
        pinocchio
        pluginlib
        rclcpp
        rclcpp_lifecycle
        realtime_tools
        std_srvs
)

pluginlib_export_plugin_description_file(
        controller_interface franka_example_controllers.xml)

install(
        TARGETS
        ${PROJECT_NAME}
        RUNTIME DESTINATION bin
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
)

install(
        DIRECTORY include/
        DESTINATION include
)

# PTP Motion example executable (binary)
add_executable(ptp_motion_example_node
    src/async_motions/ptp_motion_example_node.cpp)

target_include_directories(ptp_motion_example_node PRIVATE include ${EIGEN3_INCLUDE_DIRS})

ament_target_dependencies(ptp_motion_example_node
    rclcpp
    rclcpp_action
    franka_msgs)

install(TARGETS ptp_motion_example_node
    RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_clang_format REQUIRED)
    find_package(ament_cmake_copyright REQUIRED)
    find_package(ament_cmake_cppcheck REQUIRED)
    find_package(ament_cmake_flake8 REQUIRED)
    find_package(ament_cmake_lint_cmake REQUIRED)
    find_package(ament_cmake_pep257 REQUIRED)
    find_package(ament_cmake_xmllint REQUIRED)
    find_package(ament_cmake_gmock REQUIRED)
    find_package(controller_manager REQUIRED)
    find_package(ros2_control_test_assets REQUIRED)

    set(CPP_DIRECTORIES src include)
    ament_clang_format(CONFIG_FILE ../.clang-format ${CPP_DIRECTORIES})
    ament_copyright(src ${CPP_DIRECTORIES} package.xml)
    ament_cppcheck(${CPP_DIRECTORIES})
    ament_lint_cmake(CMakeLists.txt)
    ament_flake8()
    ament_pep257()
    ament_xmllint()
    ament_add_gmock(${PROJECT_NAME}_gravity_test test/test_gravity_compensation_example.cpp)
    target_include_directories(${PROJECT_NAME}_gravity_test PRIVATE include)
    target_link_libraries(${PROJECT_NAME}_gravity_test ${PROJECT_NAME})
    ament_target_dependencies(${PROJECT_NAME}_gravity_test
        controller_manager
        ros2_control_test_assets
    )

    ament_add_gmock(${PROJECT_NAME}_move_to_start_test test/test_move_to_start_example_controller.cpp)
    target_include_directories(${PROJECT_NAME}_move_to_start_test PRIVATE include)
    target_link_libraries(${PROJECT_NAME}_move_to_start_test ${PROJECT_NAME})
    ament_target_dependencies(${PROJECT_NAME}_move_to_start_test
        controller_manager
        ros2_control_test_assets
    )

    ament_add_gmock(${PROJECT_NAME}_cartesian_impedance_test test/test_cartesian_impedance_example_controller.cpp)
    target_include_directories(${PROJECT_NAME}_cartesian_impedance_test PRIVATE include)
    target_link_libraries(${PROJECT_NAME}_cartesian_impedance_test ${PROJECT_NAME})
    ament_target_dependencies(${PROJECT_NAME}_cartesian_impedance_test
        controller_manager
        ros2_control_test_assets
    )

    ament_add_gmock(${PROJECT_NAME}_gripper_test test/test_gripper_example_controller.cpp)
    target_include_directories(${PROJECT_NAME}_gripper_test PRIVATE include)
    target_link_libraries(${PROJECT_NAME}_gripper_test ${PROJECT_NAME})
    ament_target_dependencies(${PROJECT_NAME}_gripper_test
        controller_manager
        franka_msgs
        rclcpp
        rclcpp_action
        rclcpp_lifecycle
        ros2_control_test_assets
        std_srvs
    )

    ament_add_gmock(${PROJECT_NAME}_load_all_test
        test/test_load_all_example_controllers.cpp)
    target_include_directories(${PROJECT_NAME}_load_all_test PRIVATE include)
    target_link_libraries(${PROJECT_NAME}_load_all_test ${PROJECT_NAME})
    ament_target_dependencies(${PROJECT_NAME}_load_all_test
        controller_manager
        ros2_control_test_assets
    )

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
        ${PROJECT_NAME}
)
ament_export_dependencies(
        controller_interface
        pluginlib
        rclcpp
        rclcpp_lifecycle
        hardware_interface
        moveit_core
)
ament_package()
