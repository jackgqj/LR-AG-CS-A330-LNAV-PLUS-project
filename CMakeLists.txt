cmake_minimum_required(VERSION 3.20)
project(A333NavPlus VERSION 0.3.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# The Windows plugin must be self-contained: X-Plane calls only C entry points,
# so a static C++ runtime does not cross an ABI boundary.
if(MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

# X-Plane SDK (xpsdk checkout; CHeaders + Libraries/Win/XPLM_64.lib).
set(XPLANE_SDK_DIR "" CACHE PATH "Path to the X-Plane SDK (xpsdk) checkout")

if(NOT XPLANE_SDK_DIR)
    set(XPLANE_SDK_DIR
        "E:/SteamLibrary/steamapps/common/X-Plane 12/Aircraft/Laminar Research/Boeing757-Full/_tools/xpsdk"
        CACHE PATH "Path to the X-Plane SDK (xpsdk) checkout" FORCE)
endif()

if(NOT EXISTS "${XPLANE_SDK_DIR}/CHeaders/XPLM/XPLMPlugin.h")
    message(FATAL_ERROR
        "X-Plane SDK not found at '${XPLANE_SDK_DIR}'. "
        "Configure with -DXPLANE_SDK_DIR=<path to xpsdk>.")
endif()

# A333 owns a local snapshot of the 757 guidance engine.  Keep aircraft-specific
# VNAV fixes here instead of modifying the shared 757 project; the imported
# revision and local deltas are recorded in HANDOFF.md.
set(LVNV_GUIDANCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/vendor/lvnv"
    CACHE PATH "A333 guidance sources (guidance.cpp, bank_controller.cpp)")

if(NOT EXISTS "${LVNV_GUIDANCE_DIR}/guidance.cpp")
    message(FATAL_ERROR "A333 guidance sources not found at '${LVNV_GUIDANCE_DIR}'")
endif()

set(XPLM_INCLUDE_DIRS
    "${XPLANE_SDK_DIR}/CHeaders/XPLM"
    "${XPLANE_SDK_DIR}/CHeaders/Widgets"
)

add_library(A333NavPlus MODULE
    src/a333_plugin.cpp
    src/lnav.cpp
    src/vnav.cpp
    src/nav_resolver.cpp
    src/cifp_rf.cpp
    "${LVNV_GUIDANCE_DIR}/guidance.cpp"
    "${LVNV_GUIDANCE_DIR}/bank_controller.cpp"
)

target_include_directories(A333NavPlus PRIVATE
    ${XPLM_INCLUDE_DIRS}
    "${LVNV_GUIDANCE_DIR}"
)

target_compile_definitions(A333NavPlus PRIVATE
    XPLM200=1
    XPLM210=1
    XPLM300=1
    XPLM301=1
    XPLM303=1
)

if(MSVC)
    target_compile_options(A333NavPlus PRIVATE /W4 /permissive-)
else()
    target_compile_options(A333NavPlus PRIVATE -Wall -Wextra)
endif()

# MinGW links libstdc++-6.dll / libgcc_s_seh-1.dll dynamically by default.
# X-Plane does not ship those DLLs, so keep win.xpl self-contained.
if(MINGW)
    target_compile_options(A333NavPlus PRIVATE -pthread)
    target_link_options(A333NavPlus PRIVATE
        -static -static-libgcc -static-libstdc++ -pthread)
endif()

if(WIN32)
    target_compile_definitions(A333NavPlus PRIVATE IBM=1)
    target_link_libraries(A333NavPlus PRIVATE
        "${XPLANE_SDK_DIR}/Libraries/Win/XPLM_64.lib")
    set(A333_PLATFORM_NAME "win")
elseif(APPLE)
    target_compile_definitions(A333NavPlus PRIVATE APL=1)
    set(CMAKE_FRAMEWORK_PATH "${XPLANE_SDK_DIR}/Libraries/Mac")
    target_link_libraries(A333NavPlus PRIVATE
        "-framework XPLM"
        "-framework XPWidgets")
    target_link_options(A333NavPlus PRIVATE
        "-F${XPLANE_SDK_DIR}/Libraries/Mac"
        "-Wl,-undefined,dynamic_lookup")
    set(A333_PLATFORM_NAME "mac")
else()
    target_compile_definitions(A333NavPlus PRIVATE LIN=1)
    set(A333_PLATFORM_NAME "lin")
endif()

set_target_properties(A333NavPlus PROPERTIES
    PREFIX ""
    SUFFIX ".xpl"
    OUTPUT_NAME "${A333_PLATFORM_NAME}"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/dist/64/$<0:>"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/dist/64/$<0:>"
)

install(TARGETS A333NavPlus
    LIBRARY DESTINATION "64"
    RUNTIME DESTINATION "64"
)

enable_testing()
add_executable(cifp_rf_test
    tests/cifp_rf_test.cpp
    src/cifp_rf.cpp
)
target_include_directories(cifp_rf_test PRIVATE src "${LVNV_GUIDANCE_DIR}")
if(MINGW)
    # Do not pick up an incompatible libstdc++ from the caller's PATH.
    target_link_options(cifp_rf_test PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME cifp_rf_test COMMAND cifp_rf_test)

add_executable(rf_bank_test tests/rf_bank_test.cpp)
target_include_directories(rf_bank_test PRIVATE src "${LVNV_GUIDANCE_DIR}")
if(MINGW)
    target_link_options(rf_bank_test PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME rf_bank_test COMMAND rf_bank_test)

add_executable(rf_advance_test tests/rf_advance_test.cpp)
target_include_directories(rf_advance_test PRIVATE src)
if(MINGW)
    target_link_options(rf_advance_test PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME rf_advance_test COMMAND rf_advance_test)

# Straight leg into an RF arc: no fly-by anticipation at the tangent entry.
add_executable(rf_entry_test
    tests/rf_entry_test.cpp
    "${LVNV_GUIDANCE_DIR}/guidance.cpp"
    "${LVNV_GUIDANCE_DIR}/bank_controller.cpp"
)
target_include_directories(rf_entry_test PRIVATE src "${LVNV_GUIDANCE_DIR}")
if(MINGW)
    target_link_options(rf_entry_test PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME rf_entry_test COMMAND rf_entry_test)

add_executable(flyby_bank_test tests/flyby_bank_test.cpp)
target_include_directories(flyby_bank_test PRIVATE src "${LVNV_GUIDANCE_DIR}")
if(MINGW)
    target_link_options(flyby_bank_test PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME flyby_bank_test COMMAND flyby_bank_test)

add_executable(route_reanchor_test tests/route_reanchor_test.cpp)
target_include_directories(route_reanchor_test PRIVATE src)
if(MINGW)
    target_link_options(route_reanchor_test PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME route_reanchor_test COMMAND route_reanchor_test)

add_executable(route_book_merge_test tests/route_book_merge_test.cpp)
target_include_directories(route_book_merge_test PRIVATE src)
if(MINGW)
    target_link_options(route_book_merge_test PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME route_book_merge_test COMMAND route_book_merge_test)

add_executable(vnav_test
    tests/vnav_test.cpp
    "${LVNV_GUIDANCE_DIR}/guidance.cpp"
    "${LVNV_GUIDANCE_DIR}/bank_controller.cpp"
)
target_include_directories(vnav_test PRIVATE src "${LVNV_GUIDANCE_DIR}")
if(MINGW)
    target_link_options(vnav_test PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME vnav_test COMMAND vnav_test)

if(EXISTS "${CMAKE_SOURCE_DIR}/../analysis/cifp_root/Custom Data/CIFP/ZULS.dat")
    add_test(NAME cifp_rf_zuls_file
        COMMAND cifp_rf_test "${CMAKE_SOURCE_DIR}/../analysis/cifp_root/")
endif()
