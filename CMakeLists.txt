cmake_minimum_required(VERSION 3.16)
project(nav2_costmap_panel)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# rviz_common loads the Qt major version it was built against.  Reuse that
# target instead of selecting Qt independently, since Jazzy RViz uses Qt 5
# while current Rolling RViz uses Qt 6.
if(TARGET Qt6::Widgets)
  set(NAV2_COSTMAP_PANEL_QT_WIDGETS Qt6::Widgets)
elseif(TARGET Qt5::Widgets)
  set(NAV2_COSTMAP_PANEL_QT_WIDGETS Qt5::Widgets)
else()
  message(FATAL_ERROR "rviz_common did not export a supported Qt Widgets target")
endif()
add_library(${PROJECT_NAME} SHARED
  src/costmap_manager.cpp src/costmap_panel.cpp src/layer_card.cpp
  src/parameter_dialog.cpp src/parameter_manager.cpp
  src/mask_model.cpp src/mask_io.cpp src/mask_transport.cpp
  src/mask_canvas.cpp src/mask_editor.cpp
  include/${PROJECT_NAME}/costmap_manager.hpp include/${PROJECT_NAME}/costmap_panel.hpp
  include/${PROJECT_NAME}/layer_card.hpp include/${PROJECT_NAME}/parameter_dialog.hpp
  include/${PROJECT_NAME}/parameter_manager.hpp
  include/${PROJECT_NAME}/mask_transport.hpp
  include/${PROJECT_NAME}/mask_canvas.hpp include/${PROJECT_NAME}/mask_editor.hpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}
  PUBLIC
    pluginlib::pluginlib
    rclcpp::rclcpp
    rviz_common::rviz_common
    rviz_rendering::rviz_rendering
    ${nav_msgs_TARGETS}
    ${nav2_msgs_TARGETS}
    ${std_srvs_TARGETS}
  PRIVATE
    ${NAV2_COSTMAP_PANEL_QT_WIDGETS}
    yaml-cpp)
target_compile_definitions(${PROJECT_NAME} PRIVATE QT_NO_KEYWORDS)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)
install(TARGETS ${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES plugin_description.xml DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_namespace test/test_namespace.cpp)
  if(TARGET test_namespace)
    target_link_libraries(test_namespace ${PROJECT_NAME})
  endif()
  ament_add_gtest(test_mask_model test/test_mask_model.cpp)
  if(TARGET test_mask_model)
    target_link_libraries(test_mask_model ${PROJECT_NAME} ${NAV2_COSTMAP_PANEL_QT_WIDGETS})
  endif()
  ament_add_gtest(test_mask_gui test/test_mask_gui.cpp ENV "QT_QPA_PLATFORM=offscreen")
  if(TARGET test_mask_gui)
    target_link_libraries(test_mask_gui ${PROJECT_NAME} ${NAV2_COSTMAP_PANEL_QT_WIDGETS})
  endif()
  # Keep DDS tests enabled on normal ROS installations. Restricted environments
  # may compile them without registering execution; this is not a runtime pass.
  option(NAV2_COSTMAP_PANEL_TEST_DDS "Run mask editor tests requiring DDS sockets" ON)
  ament_add_gtest_executable(test_mask_editor test/test_mask_editor.cpp)
  if(TARGET test_mask_editor)
    target_link_libraries(test_mask_editor ${PROJECT_NAME} ${NAV2_COSTMAP_PANEL_QT_WIDGETS})
    if(NAV2_COSTMAP_PANEL_TEST_DDS)
      ament_add_gtest_test(test_mask_editor ENV "QT_QPA_PLATFORM=offscreen" "ROS_DOMAIN_ID=217"
        "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_test_logs")
    endif()
  endif()
endif()
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(pluginlib rclcpp rcl_interfaces rviz_common rviz_rendering nav_msgs std_srvs yaml_cpp_vendor)
ament_export_dependencies(nav2_msgs)
ament_package()
