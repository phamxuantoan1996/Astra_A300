cmake_minimum_required(VERSION 3.10)
project(PGV100R_Test LANGUAGES CXX)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Paths
set(INCLUDE_DIR ${PROJECT_SOURCE_DIR}/../include)
set(INCLUDE_COMMON_DIR ${PROJECT_SOURCE_DIR}/../../include_common)
set(LIBRARY_DIR ${PROJECT_SOURCE_DIR}/../library)

# Include headers
include_directories(${INCLUDE_DIR})
include_directories(${INCLUDE_COMMON_DIR})

# Create executable
add_executable(pgv100r
    ${PROJECT_SOURCE_DIR}/main.cpp
)

# Find and link pthread (if needed)
find_package(Threads REQUIRED)

# Find and link json
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP jsoncpp)
include_directories(${JSONCPP_INCLUDE_DIRS})


# Link with the static library (.a)
target_link_libraries(pgv100r
    PRIVATE
    ${LIBRARY_DIR}/libpgv100r.a
    Threads::Threads
    ${JSONCPP_LIBRARIES}
)
