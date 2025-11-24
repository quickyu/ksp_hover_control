cmake_minimum_required(VERSION 3.8)
project(ksp_hover_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(control_status_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ZLIB REQUIRED)
find_package(Protobuf REQUIRED)

add_executable(hover_control_node src/main.cpp src/hover_control_node.cpp src/position_control.cpp)

ament_target_dependencies(hover_control_node 
  rclcpp 
  geometry_msgs
  rosgraph_msgs
  control_status_msgs
  )

target_link_libraries(hover_control_node 
  Eigen3::Eigen
  ${ZLIB_LIBRARIES} 
  ${Protobuf_LIBRARIES} 
  krpc
  )  

target_include_directories(hover_control_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_compile_features(hover_control_node PUBLIC c_std_99 cxx_std_17) 
install(TARGETS hover_control_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY "launch/"
  DESTINATION "share/${PROJECT_NAME}/launch"
  PATTERN "*.launch.py")  

install(DIRECTORY "config/"
  DESTINATION "share/${PROJECT_NAME}/config"
  PATTERN "*.yaml")   

if(BUILD_TESTING)

endif()

ament_package()
