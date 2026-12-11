cmake_minimum_required(VERSION 3.8)
project(canopen_tests)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(lely_core_libraries REQUIRED)


generate_dcf(simple)
generate_dcf(canopen_system)
cogen_dcf(cia402_system)
cogen_dcf(cia402_namespaced_system)
cogen_dcf(cia402)
generate_dcf(cia402_lifecycle)
cogen_dcf(cia402_diagnostics)
generate_dcf(simple_lifecycle)
cogen_dcf(simple_diagnostics)
generate_dcf(robot_control)

install(DIRECTORY
  launch rviz urdf launch_tests
  DESTINATION share/${PROJECT_NAME}
)



if(BUILD_TESTING)
  if(CANOPEN_ENABLED)
    find_package(launch_testing_ament_cmake REQUIRED)
    add_launch_test(launch_tests/test_proxy_driver.py)
    add_launch_test(launch_tests/test_proxy_lifecycle_driver.py)
    # Cia402System on two canopen_fake_slaves CiA 402 slaves. Each test creates
    # its own vcan interface: run them with CAP_NET_ADMIN.
    foreach(engine polled synced)
      foreach(test boot hotplug link_supervision stale_command)
        add_launch_test(launch_tests/test_cia402_system_${test}.py
          TARGET test_cia402_system_${test}_${engine}
          ENV CIA402_ENGINE=${engine}
          TIMEOUT 240)
      endforeach()
    endforeach()
    # Motor402 neither streams nor caps a CSP target, holds a velocity on NaN
    # and reads no fault code by SDO: these run on the synced engine only.
    foreach(test csp velocity mode_switch stall homing fault_code)
      add_launch_test(launch_tests/test_cia402_system_${test}.py
        TARGET test_cia402_system_${test}_synced
        ENV CIA402_ENGINE=synced
        TIMEOUT 180)
    endforeach()
    # An io station on a ProxyDriver: no CiA 402 engine.
    add_launch_test(launch_tests/test_cia402_system_io.py
      TARGET test_cia402_system_io
      TIMEOUT 180)
  endif()
endif()

ament_package()
