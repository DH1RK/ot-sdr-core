# OpenTuner additions to the OnAir core (DH1RK/open_tuner #322)

# the library OpenTuner loads
add_library(ot_sdr SHARED ot_sdr.cpp)
target_link_libraries(ot_sdr PRIVATE dect2core)
target_include_directories(ot_sdr PRIVATE ${ONAIR_ROOT}/core/src)
target_compile_definitions(ot_sdr PRIVATE OTS_BUILD)
set_target_properties(ot_sdr PROPERTIES PREFIX "")
target_link_options(ot_sdr PRIVATE -static-libgcc -static-libstdc++)

# its trial and test program (dect2core: the test signal generator)
add_executable(ot_probe ot_probe.cpp)
target_link_libraries(ot_probe PRIVATE ot_sdr dect2core ws2_32)

# Windows may have an older libusb-1.0.dll in System32, which would be loaded instead of the one the
# build uses (the program then ends with 0xC0000139). A copy next to the program wins.
get_filename_component(OT_TOOLCHAIN_BIN "${CMAKE_CXX_COMPILER}" DIRECTORY)
add_custom_command(TARGET ot_sdr POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "${OT_TOOLCHAIN_BIN}/libusb-1.0.dll" "$<TARGET_FILE_DIR:ot_sdr>")
