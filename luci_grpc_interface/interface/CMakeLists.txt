# Copyright 2025 LUCI Mobility, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Find all the needed libraries for ROS
find_package(ament_cmake REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(luci_messages REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)

# Make a gRPC<-> ROS2 library
add_library(ROS2GrpcInterfaceNode
    src/interface.cpp
)

# Add all the .h files in the include dir
target_include_directories(ROS2GrpcInterfaceNode PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${pcl_conversions_INCLUDE_DIRS}
    ${geometry_msgs_INCLUDE_DIRS}
    ${nav_msgs_INCLUDE_DIRS}
    ${tf2_ros_INCLUDE_DIRS}
    ${luci_messages_INCLUDE_DIRS}
    ${std_srvs_INCLUDE_DIRS}
    ${std_msgs_INCLUDE_DIRS}
)

# Link all the libraries 
target_link_libraries(ROS2GrpcInterfaceNode PUBLIC 
    rclcpp::rclcpp 
    sensor_msgs::sensor_msgs_library
    GrpcClient
    tclap
    ${pcl_conversions_LIBRARIES}
    ${nav_msgs_LIBRARIES}
    ${geometry_msgs_LIBRARIES}
    ${tf2_ros_LIBRARIES}
    ${luci_messages_LIBRARIES}
    ${std_srvs_LIBRARIES}
    ${std_msgs_LIBRARIES}
)

# Make the interface node executable
add_executable(grpc_interface_node 
    src/main.cpp
)

# Link the libraries to the executable
target_link_libraries(grpc_interface_node ROS2GrpcInterfaceNode)

# Install to ROS expected folder in the intall dir
install (TARGETS grpc_interface_node DESTINATION lib/${PROJECT_NAME})
