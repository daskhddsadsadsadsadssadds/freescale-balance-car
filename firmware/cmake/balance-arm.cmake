# Keep the CubeMX-generated flags and linker script in their original file.
include("${CMAKE_CURRENT_LIST_DIR}/gcc-arm-none-eabi.cmake")

# Visual Studio does not inherit .vscode/settings.json. Prefer the selected
# toolchain on PATH, then try the standard Windows STM32CubeIDE installation.
set(_cube_bins "")
if(CMAKE_HOST_WIN32)
    file(GLOB _cube_bins
        "C:/ST/STM32CubeIDE_*/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin")
    list(SORT _cube_bins COMPARE NATURAL ORDER DESCENDING)
endif()

find_program(BALANCE_ARM_GCC NAMES arm-none-eabi-gcc
    HINTS ENV ARM_GCC_BIN
    PATHS ${_cube_bins}
    NO_CMAKE_FIND_ROOT_PATH REQUIRED)
get_filename_component(_arm_bin "${BALANCE_ARM_GCC}" DIRECTORY)

# Use the same installation for compilation and post-build conversion.
# Ninja runs later and may have no ARM tools in its PATH.
set(CMAKE_C_COMPILER "${BALANCE_ARM_GCC}")
set(CMAKE_ASM_COMPILER "${BALANCE_ARM_GCC}")
foreach(_tool IN ITEMS ld objcopy size)
    string(TOUPPER "${_tool}" _key)
    find_program(_path_${_key} NAMES "arm-none-eabi-${_tool}"
        PATHS "${_arm_bin}" NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH NO_CACHE REQUIRED)
    if(_tool STREQUAL "ld")
        set(CMAKE_LINKER "${_path_LD}")
    else()
        set(CMAKE_${_key} "${_path_${_key}}")
    endif()
endforeach()
