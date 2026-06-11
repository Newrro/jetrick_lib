cmake_minimum_required(VERSION 3.8)
project(jetrick_core)

# Ensure modern C++ standards
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)

# Install rules to push the workspace 'install' folder
install(DIRECTORY include/ DESTINATION include)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()