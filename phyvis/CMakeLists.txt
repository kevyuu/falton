find_package(OpenGL REQUIRED)
set(external "${PROJECT_SOURCE_DIR}/external")

add_library(glfw STATIC IMPORTED)
set_target_properties(glfw PROPERTIES
    IMPORTED_LOCATION "${external}/GLFW/lib/glfw3.lib"
    INTERFACE_INCLUDE_DIRECTORIES "${external}/GLFW/include"
)

add_library(imgui STATIC
    "${external}/ImGui/src/gl3w.c"
    "${external}/ImGui/src/imgui.cpp"
    "${external}/ImGui/src/imgui_draw.cpp"
    "${external}/ImGui/src/imgui_demo.cpp"
)
target_include_directories(imgui PUBLIC "${external}/ImGui/include")

# main.cpp includes the editor implementation files directly.
add_executable(Phyvis main.cpp)
target_include_directories(Phyvis PRIVATE "${external}")
target_link_libraries(Phyvis PRIVATE falton imgui glfw OpenGL::GL)
set_target_properties(Phyvis PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:Phyvis>"
)

# Phyvis reads and writes projects relative to its working directory.
add_custom_command(TARGET Phyvis POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${PROJECT_SOURCE_DIR}/demo" "$<TARGET_FILE_DIR:Phyvis>/demo"
    VERBATIM
)

install(TARGETS Phyvis RUNTIME DESTINATION .)
install(DIRECTORY "${PROJECT_SOURCE_DIR}/demo" DESTINATION . FILES_MATCHING PATTERN "*.pvs")
install(FILES "${PROJECT_SOURCE_DIR}/LICENSE" "${PROJECT_SOURCE_DIR}/THIRD_PARTY.md"
    "${PROJECT_SOURCE_DIR}/docs/START-HERE.txt" DESTINATION .)

set(CMAKE_INSTALL_SYSTEM_RUNTIME_DESTINATION ".")
include(InstallRequiredSystemLibraries)
