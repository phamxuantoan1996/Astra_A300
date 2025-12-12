cmake_minimum_required(VERSION 3.16)
project(Board_Extension_AMR LANGUAGES CXX)

# --- Compiler standard ---
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- Paths ---
set(INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../include)
set(INCLUDE_COMMON_DIR ${PROJECT_SOURCE_DIR}/../../include_common)
set(LIBRARY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../library)
set(SRC_FILES ${CMAKE_CURRENT_SOURCE_DIR}/main.cpp)

# --- Create executable ---
add_executable(${PROJECT_NAME} ${SRC_FILES})

# --- Include header directory ---
target_include_directories(${PROJECT_NAME}
    PUBLIC ${INCLUDE_DIR}
    PUBLIC ${INCLUDE_COMMON_DIR}
)

# --- Link prebuilt Modbus extension library ---
target_link_libraries(${PROJECT_NAME}
    PRIVATE ${LIBRARY_DIR}/libBoard_Extension_Modbus.a
)

# --- Find libmodbus ---
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBMODBUS REQUIRED libmodbus)

target_include_directories(${PROJECT_NAME} PUBLIC ${LIBMODBUS_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PRIVATE ${LIBMODBUS_LIBRARIES})

# --- Link pthread / threading ---
find_package(Threads REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP jsoncpp)
link_libraries(${JSONCPP_LIBRARIES})

target_link_libraries(${PROJECT_NAME} PRIVATE Threads::Threads ${JSONCPP_LIBRARIES})