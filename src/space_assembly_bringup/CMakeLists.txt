cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_bringup)

find_package(catkin REQUIRED)

catkin_package()

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  find_package(catkin REQUIRED COMPONENTS
    roscpp
    space_assembly_common
    std_msgs
  )

  find_program(RUBY_EXECUTABLE ruby)
  if(RUBY_EXECUTABLE)
    add_test(NAME canonical_profile_contract
      COMMAND ${RUBY_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/test/canonical_profile_contract_test.rb
    )
    add_test(NAME profile_files
      COMMAND ${RUBY_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/test/profile_files_test.rb
    )
    add_test(NAME robot_profile_consumers
      COMMAND ${RUBY_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/test/robot_profile_consumers_test.rb
    )
    add_test(NAME public_interface_contract
      COMMAND ${RUBY_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/test/public_interface_contract_test.rb
    )
    add_test(NAME hardware_safety_launch_contract
      COMMAND ${RUBY_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/test/hardware_safety_launch_test.rb
    )
    add_test(NAME legacy_launch_migration_contract
      COMMAND ${RUBY_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/test/legacy_launch_migration_test.rb
    )
  endif()

  add_rostest_gtest(profile_namespace_rostest
    test/profile_namespace.test
    test/profile_namespace_test.cpp
  )
  if(TARGET profile_namespace_rostest)
    target_compile_features(profile_namespace_rostest PRIVATE cxx_std_14)
    target_include_directories(profile_namespace_rostest PRIVATE
      ${catkin_INCLUDE_DIRS}
    )
    target_link_libraries(profile_namespace_rostest
      ${catkin_LIBRARIES}
    )
  endif()

  add_rostest_gtest(interface_namespace_rostest
    test/interface_namespace.test
    test/interface_namespace_test.cpp
  )
  if(TARGET interface_namespace_rostest)
    target_compile_features(interface_namespace_rostest PRIVATE cxx_std_17)
    target_include_directories(interface_namespace_rostest PRIVATE
      ${catkin_INCLUDE_DIRS}
    )
    target_link_libraries(interface_namespace_rostest
      ${catkin_LIBRARIES}
    )
  endif()
endif()
