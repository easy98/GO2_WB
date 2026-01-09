cmake_minimum_required(VERSION 3.5)
project(lcm_position)

# set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_BUILD_TYPE "Debug")


# DT1 ARM SDK source files
set(DT1_cpp_source
    d1t/src/msg/ArmString_.cpp
    d1t/src/msg/PubServoInfo_.cpp
    d1t/src/msg/SetServoAngle_.cpp
    d1t/src/msg/SetServoDumping_.cpp
)

include_directories(
    include
    ../lcm_types
    /usr/include/eigen3
    # DT1 ARM SDK includes
    ${CMAKE_CURRENT_SOURCE_DIR}/d1t/src
    ${CMAKE_CURRENT_SOURCE_DIR}/d1t/src/msg
)

# DT1 ARM communicates via DDS, no additional libraries needed
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR})


# add_compile_options(-std=c++14)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS "-O3 -fPIC")

include_directories(/usr/local/include/ddscxx /usr/local/include/iceoryx/v2.0.2)
link_libraries(unitree_sdk2 ddsc ddscxx rt pthread)
add_executable(lcm_position_vr_go2 lcm_position_vr_go2.cpp ${DT1_cpp_source})
target_link_libraries(lcm_position_vr_go2 lcm)

# Additional test executable for go2 stand example
# if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/go2_stand.cpp)
#     add_executable(go2_stand go2_stand.cpp ${DT1_cpp_source})
#     target_link_libraries(go2_stand lcm)
# endif()



set(CPACK_GENERATOR DEB)
set(CPACK_PACKAGE_VERSION "0.0.1")
set(CPACK_PACKAGE_CONTACT "js011107@163.com")
set(CMAKE_BUILD_TYPE Debug)
include(CPack)
