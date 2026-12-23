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

# Compile the welcome projects into the editor, using the original scenes as
# build inputs. Editing any of them also regenerates the header on rebuild.
set(scenes "${PROJECT_SOURCE_DIR}/demo")
file(GLOB external_scenes CONFIGURE_DEPENDS "${scenes}/*.pvs")
foreach(starter IN ITEMS Dominos TheoJansen SliderCrank)
    set(scene "${scenes}/${starter}.pvs")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${scene}")
    file(READ "${scene}" ${starter})
    list(REMOVE_ITEM external_scenes "${scene}")
endforeach()
configure_file(starter_projects.h.in starter_projects.h @ONLY)

# main.cpp includes the editor implementation files directly.
add_executable(Phyvis main.cpp)
target_include_directories(Phyvis PRIVATE "${external}" "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(Phyvis PRIVATE falton imgui glfw OpenGL::GL)
if(BUILD_TESTING)
    add_executable(phyvis_scene_tests ../tests/scenes.cpp phyvis_entity.cpp)
    target_include_directories(phyvis_scene_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}")
    target_link_libraries(phyvis_scene_tests PRIVATE falton)
    add_test(NAME starter_projects COMMAND phyvis_scene_tests)
    add_test(NAME external_projects COMMAND phyvis_scene_tests ${external_scenes})
endif()

set_target_properties(Phyvis PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:Phyvis>"
)

# Phyvis reads and writes projects relative to its working directory.
add_custom_command(TARGET Phyvis POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:Phyvis>/demo"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${external_scenes} "$<TARGET_FILE_DIR:Phyvis>/demo"
    VERBATIM
)

install(TARGETS Phyvis RUNTIME DESTINATION .)
install(FILES ${external_scenes} DESTINATION demo)
install(FILES "${PROJECT_SOURCE_DIR}/LICENSE" "${PROJECT_SOURCE_DIR}/THIRD_PARTY.md"
    "${PROJECT_SOURCE_DIR}/docs/START-HERE.txt" DESTINATION .)

set(CMAKE_INSTALL_SYSTEM_RUNTIME_DESTINATION ".")
include(InstallRequiredSystemLibraries)
