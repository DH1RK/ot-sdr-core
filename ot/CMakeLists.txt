# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 DH1RK
# Additional attribution term under section 7(b) of the GNU GPL v3: see ot/ADDITIONAL-TERMS.md.
# OpenTuner additions to the OnAir core (DH1RK/open_tuner #322)

# the library OpenTuner loads
add_library(ot_sdr SHARED ot_sdr.cpp ot_link.cpp)
target_link_libraries(ot_sdr PRIVATE dect2core)
target_include_directories(ot_sdr PRIVATE ${ONAIR_ROOT}/core/src)
target_compile_definitions(ot_sdr PRIVATE OTS_BUILD)
set_target_properties(ot_sdr PROPERTIES PREFIX "")
# no compiler runtime DLLs next to it
target_link_options(ot_sdr PRIVATE -static)

# its trial and test program (dect2core: the test signal generator)
add_executable(ot_probe ot_probe.cpp)
target_link_libraries(ot_probe PRIVATE ot_sdr dect2core ws2_32)

# The driver loads libiio (0.x) at run time. libiio and what it needs go next to the library; for libusb
# this also keeps Windows from loading an older libusb-1.0.dll out of System32.
get_filename_component(OT_TOOLCHAIN_BIN "${CMAKE_CXX_COMPILER}" DIRECTORY)
foreach(OT_DLL libiio.dll libiconv-2.dll libusb-1.0.dll libxml2-16.dll zlib1.dll )
  add_custom_command(TARGET ot_sdr POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${OT_TOOLCHAIN_BIN}/${OT_DLL}" "$<TARGET_FILE_DIR:ot_sdr>")
endforeach()
