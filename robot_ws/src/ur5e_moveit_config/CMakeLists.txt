cmake_minimum_required(VERSION 3.22)
project(ur5e_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)

add_executable(eyetoarm_gz_server src/gz_server.cpp)
target_compile_features(eyetoarm_gz_server PRIVATE cxx_std_17)
target_link_libraries(eyetoarm_gz_server PRIVATE gz-sim8::gz-sim8 ${CMAKE_DL_LIBS})
install(TARGETS eyetoarm_gz_server DESTINATION lib/${PROJECT_NAME})

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
ament_package()
