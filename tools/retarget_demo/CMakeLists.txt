cmake_minimum_required(VERSION 3.18)
project(RetargetDemo LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
get_filename_component(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(ASSIMP "${ROOT}/test/thirdparty/lib/win/assimp/Release")

add_executable(capture
    capture.cpp
    "${ROOT}/code/IKRigUtils.cpp"
    "${ROOT}/code/SoulFTransform.cpp"
    "${ROOT}/code/SoulIKRetargetProcessor.cpp"
    "${ROOT}/code/SoulScene.cpp"
    "${ROOT}/test/src/FBXRW.cpp"
    "${ROOT}/test/src/InitPoseConvert.cpp"
    "${ROOT}/test/src/ObjRW.cpp"
)
target_include_directories(capture PRIVATE
    "${ROOT}/code" "${ROOT}/test/src" "${ROOT}/test/thirdparty/include")
target_link_libraries(capture PRIVATE "${ASSIMP}/assimp-vc143-mt.lib")
target_compile_options(capture PRIVATE /utf-8 /MP /bigobj)
add_custom_command(TARGET capture POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${ASSIMP}/assimp-vc143-mt.dll" "$<TARGET_FILE_DIR:capture>"
    VERBATIM)

add_executable(stage stage.cpp)
target_include_directories(stage PRIVATE "${ROOT}/code")
target_compile_options(stage PRIVATE /utf-8 /openmp /O2)
