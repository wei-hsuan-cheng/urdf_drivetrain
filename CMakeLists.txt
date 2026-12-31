cmake_minimum_required(VERSION 3.16)
project(urdf_drivetrain LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

add_library(${PROJECT_NAME} SHARED src/drivetrain.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PRIVATE tinyxml2::tinyxml2)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# The Python twin of the parser (urdf_drivetrain/__init__.py), for Python nodes and scripts.
ament_python_install_package(${PROJECT_NAME})
# The module once more, alone, for interpreters that do not take ROS's PYTHONPATH (e.g. a solver venv):
# put share/urdf_drivetrain/python on their path.
install(DIRECTORY ${PROJECT_NAME} DESTINATION share/${PROJECT_NAME}/python PATTERN "__pycache__" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(drivetrain_test test/drivetrain_test.cpp)
  target_link_libraries(drivetrain_test ${PROJECT_NAME})
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_drivetrain_py test/test_drivetrain.py)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(tinyxml2_vendor TinyXML2)
ament_package()
