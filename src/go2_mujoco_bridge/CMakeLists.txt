# go2_mujoco_bridge: the Python bridge (go2_mujoco_bridge/), its skill interfaces (action/, msg/) and the C++ ros2_control
# hardware interface (src/go2_bridge_system.cpp). ament_cmake because a pluginlib plugin and rosidl need CMake; the Python
# modules are installed into the package rosidl generates and the console scripts are generated below.
cmake_minimum_required(VERSION 3.8)
project(go2_mujoco_bridge)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  action/ExecuteSkill.action msg/SkillState.msg msg/SafetyState.msg
  DEPENDENCIES builtin_interfaces)

add_library(go2_bridge_system SHARED src/go2_bridge_system.cpp)
target_compile_features(go2_bridge_system PUBLIC cxx_std_17)
ament_target_dependencies(go2_bridge_system hardware_interface pluginlib rclcpp rclcpp_lifecycle sensor_msgs)
pluginlib_export_plugin_description_file(hardware_interface go2_bridge_system.xml)
install(TARGETS go2_bridge_system LIBRARY DESTINATION lib)

# rosidl_generate_interfaces already calls ament_python_install_package(go2_mujoco_bridge) for the generated action/ and
# msg/ modules (a second call is a CMake target clash), so the hand-written modules join that package with install(FILES),
# which --symlink-install turns into symlinks (install(DIRECTORY ... FILES_MATCHING) would copy)
file(GLOB py_modules ${PROJECT_NAME}/*.py)
list(REMOVE_ITEM py_modules ${CMAKE_CURRENT_SOURCE_DIR}/${PROJECT_NAME}/__init__.py)
install(FILES ${py_modules} DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME})
# console scripts (what setup.py entry_points made before): lib/<package>/<name> runs <module>.<function>()
foreach(ep bridge:bridge:main bridge_lifecycle:bridge:main_lifecycle probe:probe:main tf_check:clients:tf_main
           action_check:clients:action_main)
  string(REPLACE ":" ";" parts ${ep})
  list(GET parts 0 name)
  list(GET parts 1 mod)
  list(GET parts 2 fn)
  file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/scripts/${name}
       "#!/usr/bin/python3\nfrom go2_mujoco_bridge.${mod} import ${fn}\n${fn}()\n")
  # --symlink-install links to this file, so it must be executable itself (ros2 run lists only executables)
  file(CHMOD ${CMAKE_CURRENT_BINARY_DIR}/scripts/${name} PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ
       GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)
  install(PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/scripts/${name} DESTINATION lib/${PROJECT_NAME})
endforeach()
install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME})

ament_package()
