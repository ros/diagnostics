cmake_minimum_required(VERSION 3.20)
project(diagnostic_common_diagnostics)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
    ${PROJECT_NAME}/cpu_monitor.py
    ${PROJECT_NAME}/ntp_monitor.py
    ${PROJECT_NAME}/ram_monitor.py
    ${PROJECT_NAME}/sensors_monitor.py
    ${PROJECT_NAME}/hd_monitor.py
    DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    find_package(launch_testing_ament_cmake REQUIRED)
    find_package(ament_cmake_pytest REQUIRED)
    ament_lint_auto_find_test_dependencies()

    ament_add_pytest_test(
        test_cpu_monitor
        test/systemtest/test_cpu_monitor.py
        TIMEOUT 10)

    ament_add_pytest_test(
        test_ntp_monitor
        test/systemtest/test_ntp_monitor.py
        TIMEOUT 30)

    ament_add_pytest_test(
        test_sensors_monitor
        test/systemtest/test_sensors_monitor.py
        TIMEOUT 10)

    add_launch_test(
        test/systemtest/test_ntp_monitor_launchtest.py
        TARGET ntp_monitor_launchtest
        TIMEOUT 20)

    add_launch_test(
        test/systemtest/test_hd_monitor_launchtest.py
        TARGET hd_monitor_launchtest
        TIMEOUT 20)
endif()

ament_package()
