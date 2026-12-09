cmake_minimum_required(VERSION 3.15)
project(rigidbody2d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(SDL2 REQUIRED)

add_executable(rigidbody2d
    src/main.cpp
    src/world.cpp
)

target_include_directories(rigidbody2d PRIVATE ${SDL2_INCLUDE_DIRS})

if(TARGET SDL2::SDL2)
    target_link_libraries(rigidbody2d PRIVATE SDL2::SDL2)
    if(TARGET SDL2::SDL2main)
        target_link_libraries(rigidbody2d PRIVATE SDL2::SDL2main)
    endif()
else()
    target_link_libraries(rigidbody2d PRIVATE ${SDL2_LIBRARIES})
endif()
