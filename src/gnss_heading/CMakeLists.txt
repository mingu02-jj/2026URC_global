cmake_minimum_required(VERSION 3.8)
project(gnss_heading)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Install Python package (gnss_heading/)
ament_python_install_package(${PROJECT_NAME})

# Install the node as a libexec executable (ros2 launch expects this)
install(PROGRAMS
  ${PROJECT_NAME}/heading_bridge_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME heading_bridge
)

# Install launch/config + package metadata
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)

install(FILES resource/${PROJECT_NAME}
  DESTINATION share/ament_index/resource_index/packages
)

ament_package()
