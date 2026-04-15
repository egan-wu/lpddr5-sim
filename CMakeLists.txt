cmake_minimum_required(VERSION 3.16)
project(lpddr5_sim VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---------------------------------------------------------------------------
# Simulation library
# ---------------------------------------------------------------------------
add_library(lpddr5_sim STATIC
    src/timing.cpp
    src/address_map.cpp
    src/bank.cpp
    src/rank.cpp
    src/refresh.cpp
    src/channel.cpp
    src/device.cpp
    src/axi_traffic.cpp
    src/axi_player.cpp
    src/controller.cpp
)
target_include_directories(lpddr5_sim PUBLIC include)
target_compile_options(lpddr5_sim PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
)

# ---------------------------------------------------------------------------
# Basic test executable
# ---------------------------------------------------------------------------
add_executable(test_basic tests/test_basic.cpp)
target_link_libraries(test_basic PRIVATE lpddr5_sim)
target_compile_options(test_basic PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra>
)

enable_testing()
add_test(NAME basic COMMAND test_basic)

# ---------------------------------------------------------------------------
# Traffic benchmark executable
# ---------------------------------------------------------------------------
add_executable(test_traffic tests/test_traffic.cpp)
target_link_libraries(test_traffic PRIVATE lpddr5_sim)
target_compile_options(test_traffic PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -O2>
)
add_test(NAME traffic COMMAND test_traffic)

# ---------------------------------------------------------------------------
# AXI traffic player executable
# ---------------------------------------------------------------------------
add_executable(axi_player tests/test_axi_traffic.cpp)
target_link_libraries(axi_player PRIVATE lpddr5_sim)
target_compile_options(axi_player PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -O2>
)

# ---------------------------------------------------------------------------
# Real-world scenario benchmark executable
# ---------------------------------------------------------------------------
add_executable(test_scenarios tests/test_scenarios.cpp)
target_link_libraries(test_scenarios PRIVATE lpddr5_sim)
target_compile_options(test_scenarios PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -O2>
)
add_test(NAME scenarios COMMAND test_scenarios)

# ---------------------------------------------------------------------------
# Optional: compile with sanitizers in Debug builds
# ---------------------------------------------------------------------------
option(LPDDR5_SANITIZE "Build with AddressSanitizer + UBSan" OFF)
if (LPDDR5_SANITIZE)
    target_compile_options(lpddr5_sim  PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options   (lpddr5_sim  PUBLIC -fsanitize=address,undefined)
    target_compile_options(test_basic  PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options   (test_basic  PUBLIC -fsanitize=address,undefined)
endif()
