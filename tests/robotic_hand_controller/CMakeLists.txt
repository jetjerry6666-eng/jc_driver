set(EXE_NAME robotic_hand_controller)


find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_subdirectory(${PROJECT_SOURCE_DIR}/utils
    ${PROJECT_SOURCE_DIR}/build/${TEST_TARGET}/utils)
add_subdirectory(${PROJECT_SOURCE_DIR}/thirdparty
    ${PROJECT_SOURCE_DIR}/build/${TEST_TARGET}/thirdparty)
add_subdirectory(${PROJECT_SOURCE_DIR}/services
    ${PROJECT_SOURCE_DIR}/build/${TEST_TARGET}/services)
add_subdirectory(${PROJECT_SOURCE_DIR}/drivers
    ${PROJECT_SOURCE_DIR}/build/${TEST_TARGET}/drivers)
add_subdirectory(${PROJECT_SOURCE_DIR}/application
    ${PROJECT_SOURCE_DIR}/build/${TEST_TARGET}/application)

file(GLOB CPP_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
file(GLOB C_SOURCES   "${CMAKE_CURRENT_SOURCE_DIR}/*.c")

add_executable(${EXE_NAME} ${CPP_SOURCES})
target_sources(${EXE_NAME}
    PRIVATE
        ${C_SOURCES}
)

ament_target_dependencies(${EXE_NAME}
    rclcpp
    std_msgs
)
target_link_libraries(${EXE_NAME}

        MotorDriver::encos
        MotorDriver::omnipicker
        MotorDriver::zlac
        Services::sharedMem
        dyp
        cpp-readline
        application
        pthread
        rt
)