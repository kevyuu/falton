cmake_minimum_required(VERSION 3.21)
project(Falton LANGUAGES CXX)

option(FALTON_BUILD_EDITOR "Build the Phyvis editor for Windows x64" ${MSVC})
add_subdirectory(Falton)

include(CTest)
if(BUILD_TESTING)
    add_subdirectory(tests)
endif()

if(FALTON_BUILD_EDITOR)
    if(NOT MSVC OR NOT CMAKE_CXX_COMPILER_ARCHITECTURE_ID STREQUAL "x64")
        message(FATAL_ERROR "Phyvis uses the bundled MSVC x64 GLFW library. For the engine alone, set -DFALTON_BUILD_EDITOR=OFF.")
    endif()
    enable_language(C)
    add_subdirectory(phyvis)

    set(CPACK_GENERATOR ZIP)
    set(CPACK_PACKAGE_FILE_NAME "Falton-Windows-x64")
    set(CPACK_PACKAGE_DIRECTORY "${CMAKE_BINARY_DIR}/dist")
    include(CPack)
endif()
