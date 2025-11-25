cmake_minimum_required(VERSION 3.5)
set(CMAKE_CXX_STANDARD 17)
set(LIB_NAME encos)

find_package(Boost REQUIRED)

file(GLOB CPP_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
file(GLOB C_SOURCES   "${CMAKE_CURRENT_SOURCE_DIR}/*.c")

add_library(${LIB_NAME} ${CPP_SOURCES})
add_library(MotorDriver::${LIB_NAME} ALIAS ${LIB_NAME})
target_sources(${LIB_NAME}
    PRIVATE
        ${C_SOURCES}
)

target_include_directories(${LIB_NAME}
    PUBLIC
        ${Boost_INCLUDE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(${LIB_NAME}
    PUBLIC
        utils
    PRIVATE
        Services::ethercat
        MotorDriver::zlac
)
