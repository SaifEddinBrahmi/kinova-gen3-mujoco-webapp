cmake_minimum_required(VERSION 3.10)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 11)

set(PROJECT_NAME MyFirstFSMController)
set(PROJECT_DESCRIPTION "MyFirstFSMController")
set(PROJECT_URL "")

project(${PROJECT_NAME} CXX)

include(CTest)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Check if the project is built inside mc_rtc
if(NOT TARGET mc_rtc::mc_control)
  find_package(mc_rtc REQUIRED)
endif()

add_subdirectory(src)

if(BUILD_TESTING)
  add_executable(test_planar_admittance tests/test_planar_admittance.cpp)
  target_include_directories(test_planar_admittance PRIVATE src/states)
  target_link_libraries(test_planar_admittance PRIVATE mc_rtc::mc_rtc_utils)
  add_test(NAME planar_admittance_utils COMMAND test_planar_admittance)
endif()

set(AROBASE "@")
configure_file(etc/MyFirstFSMController.in.yaml "${CMAKE_CURRENT_BINARY_DIR}/etc/MyFirstFSMController.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/MyFirstFSMController.yaml" DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc")
