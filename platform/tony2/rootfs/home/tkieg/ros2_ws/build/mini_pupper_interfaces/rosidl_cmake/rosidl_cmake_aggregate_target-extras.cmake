# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target mini_pupper_interfaces::mini_pupper_interfaces
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${mini_pupper_interfaces_TARGETS}.
if(mini_pupper_interfaces_TARGETS AND NOT TARGET mini_pupper_interfaces::mini_pupper_interfaces)
  add_library(mini_pupper_interfaces::mini_pupper_interfaces INTERFACE IMPORTED)
  set_target_properties(mini_pupper_interfaces::mini_pupper_interfaces PROPERTIES
    INTERFACE_LINK_LIBRARIES "${mini_pupper_interfaces_TARGETS}")
endif()
