cmake_minimum_required(VERSION 3.5)
project(serial)

set(CMAKE_CXX_STANDARD 11)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

if(APPLE)
    find_library(IOKIT_LIBRARY IOKit)
    find_library(FOUNDATION_LIBRARY Foundation)
elseif(UNIX)
    set(EXTRA_LIBS rt pthread)
elseif(WIN32)
    set(EXTRA_LIBS setupapi)
endif()

set(SERIAL_SOURCES
    src/serial.cc
    include/serial/serial.h
    include/serial/v8stdint.h
)

if(APPLE)
    list(APPEND SERIAL_SOURCES
        src/impl/unix.cc
        src/impl/list_ports/list_ports_osx.cc
    )
elseif(UNIX)
    list(APPEND SERIAL_SOURCES
        src/impl/unix.cc
        src/impl/list_ports/list_ports_linux.cc
    )
elseif(WIN32)
    list(APPEND SERIAL_SOURCES
        src/impl/win.cc
        src/impl/list_ports/list_ports_win.cc
    )
endif()

add_library(serial STATIC ${SERIAL_SOURCES})
target_link_libraries(serial ${EXTRA_LIBS})

target_include_directories(serial
    PUBLIC
        (${CMAKE_CURRENT_SOURCE_DIR}/include/serial)
)

install(DIRECTORY include/serial DESTINATION include)
