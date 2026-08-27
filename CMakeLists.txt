cmake_minimum_required(VERSION 3.8...3.14)
project(remap_plugin_robot)

add_compile_options(-fPIC)

list(APPEND CMAKE_MODULE_PATH "${FIND_OPENVDB_PATH}")

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# Targets
ament_auto_add_library(${PROJECT_NAME} SHARED
src/remap_plugin_robot/plugin_robot.cpp)

pluginlib_export_plugin_description_file(remap_plugin_base plugins.xml)

# Testing
if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()
endif()

ament_index_register_resource("pal_configuration.remap_manager" CONTENT config/00-robot.yml)

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR INSTALL_TO_SHARE config)
