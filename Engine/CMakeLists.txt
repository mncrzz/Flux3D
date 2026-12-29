set(lua_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/libs/lua")
file(GLOB LUA_SOURCES "${lua_SOURCE_DIR}/*.c")
list(FILTER LUA_SOURCES EXCLUDE REGEX "(lua|luac|onelua)\\.c$")
add_library(lua54 STATIC ${LUA_SOURCES})
target_include_directories(lua54 PUBLIC "${lua_SOURCE_DIR}")

# Local dependencies
set(GLFW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/libs/glfw)
set(GLM_DIR ${CMAKE_CURRENT_SOURCE_DIR}/libs/glm)
set(BULLET_DIR ${CMAKE_CURRENT_SOURCE_DIR}/libs/bullet3)
set(ASSIMP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/libs/assimp)
# Pinned v1.92.6-docking. Local checkout keeps the editor build offline.
set(IMGUI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/libs/imgui-docking)

add_library(assimp STATIC IMPORTED)
set_target_properties(assimp PROPERTIES
    IMPORTED_LOCATION "${ASSIMP_DIR}/lib/x64/assimp-vc143-mt.lib"
    INTERFACE_INCLUDE_DIRECTORIES "${ASSIMP_DIR}/include"
)

add_library(glfw STATIC IMPORTED)
set_target_properties(glfw PROPERTIES
    IMPORTED_LOCATION "${GLFW_DIR}/lib/glfw3.lib"
    INTERFACE_INCLUDE_DIRECTORIES "${GLFW_DIR}/include"
)

add_library(glm INTERFACE IMPORTED)
set_target_properties(glm PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${GLM_DIR}"
)

add_library(glad STATIC ${CMAKE_CURRENT_SOURCE_DIR}/libs/glad.c)
target_include_directories(glad PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_library(stb_image STATIC ${CMAKE_CURRENT_SOURCE_DIR}/libs/stb_image.cpp)
if(WIN32)
    target_compile_definitions(stb_image PRIVATE STBI_WINDOWS_UTF8)
endif()
target_include_directories(stb_image PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

set(IMGUI_SOURCES
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
    ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
)
add_library(imgui STATIC ${IMGUI_SOURCES})
target_include_directories(imgui PUBLIC
    ${IMGUI_DIR}
    ${IMGUI_DIR}/backends
    ${GLFW_DIR}/include
)

set(CMAKE_MAP_IMPORTED_CONFIG_MINSIZEREL Release)
add_library(BulletSoftBody STATIC IMPORTED)
set_target_properties(BulletSoftBody PROPERTIES
    IMPORTED_LOCATION_DEBUG "${BULLET_DIR}/lib/BulletSoftBody_Debug.lib"
    IMPORTED_LOCATION_RELEASE "${BULLET_DIR}/lib/BulletSoftBody.lib"
    IMPORTED_LOCATION_RELWITHDEBINFO "${BULLET_DIR}/lib/BulletSoftBody.lib"
    INTERFACE_INCLUDE_DIRECTORIES "${BULLET_DIR}/src"
)
add_library(BulletDynamics STATIC IMPORTED)
set_target_properties(BulletDynamics PROPERTIES
    IMPORTED_LOCATION_DEBUG "${BULLET_DIR}/lib/BulletDynamics_Debug.lib"
    IMPORTED_LOCATION_RELEASE "${BULLET_DIR}/lib/BulletDynamics.lib"
    IMPORTED_LOCATION_RELWITHDEBINFO "${BULLET_DIR}/lib/BulletDynamics.lib"
    INTERFACE_INCLUDE_DIRECTORIES "${BULLET_DIR}/src"
)
add_library(BulletCollision STATIC IMPORTED)
set_target_properties(BulletCollision PROPERTIES
    IMPORTED_LOCATION_DEBUG "${BULLET_DIR}/lib/BulletCollision_Debug.lib"
    IMPORTED_LOCATION_RELEASE "${BULLET_DIR}/lib/BulletCollision.lib"
    IMPORTED_LOCATION_RELWITHDEBINFO "${BULLET_DIR}/lib/BulletCollision.lib"
    INTERFACE_INCLUDE_DIRECTORIES "${BULLET_DIR}/src"
)
add_library(LinearMath STATIC IMPORTED)
set_target_properties(LinearMath PROPERTIES
    IMPORTED_LOCATION_DEBUG "${BULLET_DIR}/lib/LinearMath_Debug.lib"
    IMPORTED_LOCATION_RELEASE "${BULLET_DIR}/lib/LinearMath.lib"
    IMPORTED_LOCATION_RELWITHDEBINFO "${BULLET_DIR}/lib/LinearMath.lib"
    INTERFACE_INCLUDE_DIRECTORIES "${BULLET_DIR}/src"
)

unset(CMAKE_MAP_IMPORTED_CONFIG_MINSIZEREL)
add_library(FluxRuntime STATIC
    src/core/Engine.cpp
    src/core/FrameCapture.cpp
    src/core/Validation.cpp
    src/scene/World.cpp
    src/scene/SceneTree.cpp
    src/scene/Simulation.cpp
    src/scene/LibraryCollider.cpp
    src/scene/PieceLibrary.cpp
    src/project/ProjectManager.cpp
    src/renderer/Shader.cpp
    src/renderer/MaterialGraph.cpp
    src/renderer/MaterialRender.cpp
    src/renderer/RenderSystem.cpp
    src/renderer/AssetImports.cpp
    src/renderer/FrameMetrics.cpp
    src/renderer/EnvironmentRenderer.cpp
    src/renderer/ViewRig.cpp
    src/renderer/HandRig.cpp
    src/scripting/LuaEngine.cpp
    src/ui/GameUISystem.cpp
    src/audio/AudioEngine.cpp
)
add_library(FluxEditor STATIC
    src/editor/EditorUI.cpp
    src/editor/ViewportPicking.cpp
    src/editor/CodeBuffer.cpp
    src/editor/CodeEditor.cpp
    src/editor/GraphEditor.cpp
    src/editor/Workspace.cpp
    src/editor/ProjectHub.cpp
    src/editor/GlassLayer.cpp
    src/editor/ControlDeck.cpp
    src/editor/Telemetry.cpp
    src/editor/StudioShell.cpp
    src/editor/Properties.cpp
    src/editor/SceneActions.cpp
    src/editor/History.cpp
)
set(FLUX_ENTRY src/main.cpp)
if(WIN32)
    list(APPEND FLUX_ENTRY src/Flux3D.rc)
endif()
add_executable(Flux3D WIN32 src/Launcher.cpp src/Flux3D.rc)
set_target_properties(Flux3D PROPERTIES MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
add_executable(FluxStudio ${FLUX_ENTRY})
add_executable(FluxPlayer ${FLUX_ENTRY})
target_compile_definitions(FluxPlayer PRIVATE FLUX_PLAYER=1)
target_include_directories(FluxRuntime PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${GLFW_DIR}/include
    ${GLM_DIR}
    ${BULLET_DIR}/src
    ${ASSIMP_DIR}/include
)

target_link_libraries(FluxRuntime PUBLIC
    glfw
    glm
    glad
    stb_image
    lua54
    assimp
    BulletSoftBody
    BulletDynamics
    BulletCollision
    LinearMath
    opengl32
)
if(WIN32)
    target_link_libraries(FluxRuntime PUBLIC gdi32 shell32 winmm)
    target_link_libraries(FluxEditor PRIVATE comdlg32)
endif()
target_link_libraries(FluxEditor PUBLIC FluxRuntime imgui)
target_link_libraries(FluxStudio PRIVATE FluxEditor)
target_link_libraries(FluxPlayer PRIVATE FluxRuntime)
add_dependencies(FluxStudio FluxPlayer)
add_dependencies(Flux3D FluxStudio)
if(MSVC)
    target_link_options(FluxStudio PRIVATE $<$<CONFIG:Debug>:/NODEFAULTLIB:MSVCRT>)
    target_link_options(FluxPlayer PRIVATE $<$<CONFIG:Debug>:/NODEFAULTLIB:MSVCRT>)
    set(CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS_SKIP TRUE)
    include(InstallRequiredSystemLibraries)
    foreach(crt IN LISTS CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS)
        if(crt MATCHES "/(vcruntime140(_1)?|msvcp140)\\.dll$")
            add_custom_command(TARGET FluxPlayer POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${crt}" "$<TARGET_FILE_DIR:FluxPlayer>" VERBATIM)
        endif()
    endforeach()
endif()

add_custom_command(TARGET FluxPlayer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${ASSIMP_DIR}/bin/assimp-vc143-mt.dll"
    "$<TARGET_FILE_DIR:FluxPlayer>/assimp-vc143-mt.dll"
    VERBATIM)
set_property(TARGET FluxStudio Flux3D PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
# CMake can normalize a relative "." prefix to an empty string on Windows.
# Validate the effective prefix at install time, including --prefix overrides.
install(CODE [[
    if(NOT IS_ABSOLUTE "${CMAKE_INSTALL_PREFIX}" OR "${CMAKE_INSTALL_PREFIX}" MATCHES "^([A-Za-z]:)?/*$")
        message(FATAL_ERROR "Choose an absolute Flux3D install directory below the drive root.")
    endif()
]])
install(TARGETS Flux3D RUNTIME DESTINATION .)
install(TARGETS FluxStudio FluxPlayer RUNTIME DESTINATION Engine/Bin)
install(FILES "${ASSIMP_DIR}/bin/assimp-vc143-mt.dll" DESTINATION Engine/Bin)
foreach(crt IN LISTS CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS)
    if(crt MATCHES "/(vcruntime140(_1)?|msvcp140)\\.dll$")
        install(FILES "${crt}" DESTINATION Engine/Bin)
    endif()
endforeach()
if(NOT CMAKE_INSTALL_PREFIX STREQUAL CMAKE_SOURCE_DIR)
    install(DIRECTORY shaders sounds fonts templates DESTINATION Engine)
    install(FILES textures/icon.ico DESTINATION Engine/textures)
    install(FILES THIRD_PARTY.txt DESTINATION Engine)
    install(FILES docs/START.txt "${CMAKE_SOURCE_DIR}/LICENSE.txt" DESTINATION .)
endif()

if(BUILD_TESTING)
    add_executable(FluxCodeTests tests/CodeBufferTests.cpp src/editor/CodeBuffer.cpp)
    target_include_directories(FluxCodeTests PRIVATE src)
    add_test(NAME CodeBuffer COMMAND FluxCodeTests)
    add_executable(FluxGraphTests tests/MaterialGraphTests.cpp src/renderer/MaterialGraph.cpp)
    target_include_directories(FluxGraphTests PRIVATE src ${GLM_DIR})
    add_test(NAME MaterialGraph COMMAND FluxGraphTests)
    add_executable(FluxPhysicsTests tests/PhysicsTests.cpp)
    target_link_libraries(FluxPhysicsTests PRIVATE FluxRuntime)
    add_test(NAME Physics COMMAND FluxPhysicsTests)
    set_tests_properties(Physics PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
    add_dependencies(FluxPhysicsTests FluxPlayer)

    add_executable(FluxProjectTests tests/ProjectTests.cpp)
    target_link_libraries(FluxProjectTests PRIVATE FluxRuntime)
    add_dependencies(FluxProjectTests FluxPlayer)
    add_test(NAME Project COMMAND FluxProjectTests)
endif()
