# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# "Trim" the build. Include the minimal set of components, main, and anything it depends on.
idf_build_set_property(MINIMAL_BUILD ON)
project(proxmark5_ble_wifi_module)

# <name>.sha512.txt next to the image, `pm5 bwm upgrade` refuses an image without it
idf_build_get_property(build_dir BUILD_DIR)
add_custom_command(TARGET gen_project_binary POST_BUILD
    COMMAND ${CMAKE_COMMAND} -DBIN=${build_dir}/${CMAKE_PROJECT_NAME}.bin -P ${CMAKE_CURRENT_SOURCE_DIR}/tools/sha512.cmake
    VERBATIM)
