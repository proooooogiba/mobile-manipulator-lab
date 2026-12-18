cmake_minimum_required(VERSION 3.16)
project(mobile_manipulator)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/arm_demo.py DESTINATION lib/${PROJECT_NAME} RENAME arm_demo)

install(FILES scripts/motion.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(model test/test_model.py)
endif()
ament_package()
