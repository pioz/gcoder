cmake_minimum_required(VERSION 3.28)   # FetchContent EXCLUDE_FROM_ALL
project(gcoder C CXX)
# An optimised build unless asked otherwise: the simulation is several times slower without it.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)             # gnu11: M_PI and the POSIX calls on glibc and MinGW
set(CMAKE_CXX_STANDARD 17)          # Clipper2 needs C++17; only src/clip.cpp is C++
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
# gcoder plays no sound: leave raylib's audio module, and the decoders it bundles, out of the build.
set(CUSTOMIZE_BUILD ON CACHE BOOL "" FORCE)
set(SUPPORT_MODULE_RAUDIO OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)  # dependencies must not register their own tests
# Release tarballs: far smaller than a git clone, which stalls on some networks.
FetchContent_Declare(raylib
    URL https://github.com/raysan5/raylib/archive/refs/tags/6.2.tar.gz
    URL_HASH SHA256=df7a13129b1bec9e73a6962efff170beba310ee6eab8f94cd000b7316b4db5ee
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    EXCLUDE_FROM_ALL)   # keeps the dependencies out of `cmake --install`
FetchContent_Declare(libyaml
    URL https://github.com/yaml/libyaml/archive/refs/tags/0.2.7.tar.gz
    URL_HASH SHA256=7f76964485c67dc4e1537fdfd4ad5c8772bcef501c5451b617e43f831034994e
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    EXCLUDE_FROM_ALL)   # keeps the dependencies out of `cmake --install`
FetchContent_Declare(miniz
    URL https://github.com/richgel999/miniz/archive/refs/tags/3.1.1.tar.gz
    URL_HASH SHA256=8bb29c7bd6f22356e5583e794bed4a0b3e6dfcbcadb49974fc9270ccca1e5557
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    EXCLUDE_FROM_ALL)   # keeps the dependencies out of `cmake --install`
set(CLIPPER2_UTILS OFF CACHE BOOL "" FORCE)
set(CLIPPER2_EXAMPLES OFF CACHE BOOL "" FORCE)
set(CLIPPER2_TESTS OFF CACHE BOOL "" FORCE)
set(CLIPPER2_USINGZ OFF CACHE STRING "" FORCE)
FetchContent_Declare(Clipper2
    URL https://github.com/AngusJohnson/Clipper2/archive/refs/tags/Clipper2_1.5.4.tar.gz
    URL_HASH SHA256=9d8a35a29d04cd1b7b45f542c0ba48015feece1210036ea9e4efaad3140af4b0
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    EXCLUDE_FROM_ALL
    SOURCE_SUBDIR CPP)
FetchContent_MakeAvailable(raylib libyaml miniz Clipper2)

# Windows is built with MinGW-w64 (GCC); the Microsoft compiler is not supported.
set(GCODER_WARNINGS -Wall -Wextra)

file(GLOB CORE_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/src/*.c)
list(FILTER CORE_SOURCES EXCLUDE REGEX "/(main|viewer)\\.c$")
list(APPEND CORE_SOURCES ${CMAKE_SOURCE_DIR}/src/clip.cpp)

add_library(gcoder_core STATIC ${CORE_SOURCES})
target_include_directories(gcoder_core PUBLIC ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(gcoder_core PUBLIC yaml miniz)
target_link_libraries(gcoder_core PRIVATE Clipper2)
if(UNIX AND NOT APPLE)
    target_link_libraries(gcoder_core PUBLIC m)
endif()
target_compile_options(gcoder_core PRIVATE ${GCODER_WARNINGS})
if(WIN32)
    target_link_libraries(gcoder_core PUBLIC shell32)     # CommandLineToArgvW, in platform.c
endif()

add_executable(gcoder src/main.c src/viewer.c)
target_link_libraries(gcoder PRIVATE gcoder_core raylib)
target_compile_options(gcoder PRIVATE ${GCODER_WARNINGS})
if(MINGW)
    # one self-contained gcoder.exe: no MinGW runtime DLLs to ship beside it
    target_link_options(gcoder PRIVATE -static)
endif()

enable_testing()

function(gcoder_test name)
    set(srcs ${CMAKE_SOURCE_DIR}/tests/${name}.c)
    if(EXISTS ${CMAKE_SOURCE_DIR}/tests/shapes.c)
        list(APPEND srcs ${CMAKE_SOURCE_DIR}/tests/shapes.c)
    endif()
    add_executable(${name} ${srcs})
    target_include_directories(${name} PRIVATE ${CMAKE_SOURCE_DIR}/tests)
    target_link_libraries(${name} PRIVATE gcoder_core)
    target_compile_options(${name} PRIVATE ${GCODER_WARNINGS})
    target_compile_definitions(${name} PRIVATE TEST_DATA_DIR="${CMAKE_SOURCE_DIR}/tests/data")
    add_test(NAME ${name} COMMAND ${name})
endfunction()

gcoder_test(test_config)

gcoder_test(test_models)
gcoder_test(test_shape)
gcoder_test(test_layers)
gcoder_test(test_features)
gcoder_test(test_toolpath)
gcoder_test(test_gcode)
gcoder_test(test_heightmap)
gcoder_test(test_simulate)
gcoder_test(test_player)

gcoder_test(test_cli)

install(TARGETS gcoder RUNTIME DESTINATION bin)
