cmake_minimum_required(VERSION 3.5)
set(CMAKE_CXX_STANDARD 17)
set(LIB_NAME utils)

file(GLOB CPP_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
file(GLOB C_SOURCES   "${CMAKE_CURRENT_SOURCE_DIR}/*.c")

add_library(${LIB_NAME} ${CPP_SOURCES})
target_sources(${LIB_NAME}
    PRIVATE
        ${C_SOURCES}
)

target_include_directories(${LIB_NAME}
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)
