cmake_minimum_required(VERSION 3.8)
project(omniplanner_cmu)

find_package(ament_cmake REQUIRED)

# Install-only: launch file, RViz config and measurement nodes. tsdf_layer.py sits next to the
# nodes so they can import it.
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/explored_volume_node.py
  scripts/bev_map_node.py
  scripts/metrics_image_node.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/tsdf_layer.py DESTINATION lib/${PROJECT_NAME})

ament_package()
