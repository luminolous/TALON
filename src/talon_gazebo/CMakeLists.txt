cmake_minimum_required(VERSION 3.8)
project(talon_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gz_gui_vendor REQUIRED)
find_package(gz-gui8 REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Qml Quick)

add_library(TankKeyboard SHARED src/TankKeyboard.cc src/TankKeyboard.qrc)
set_target_properties(TankKeyboard PROPERTIES AUTOMOC ON AUTORCC ON)
target_compile_features(TankKeyboard PRIVATE cxx_std_17)
target_link_libraries(TankKeyboard PRIVATE
  gz-gui8::gz-gui8
  Qt5::Core
  Qt5::Qml
  Qt5::Quick
)
install(TARGETS TankKeyboard
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY config launch worlds models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/tank_command_guard.py
  scripts/tank_patrol.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
