# CMake toolchain file for ST Arm Clang (LLVM 19 + starm-lld + Picolibc)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Locate starm-clang toolchain directory
if(DEFINED ENV{STARM_CLANG_DIR} AND EXISTS "$ENV{STARM_CLANG_DIR}/starm-clang.exe")
    set(STARM_TOOLCHAIN_BIN "$ENV{STARM_CLANG_DIR}")
elseif(EXISTS "C:/Danpianji/STM32CubeCLT_1.19.0/st-arm-clang/bin/starm-clang.exe")
    set(STARM_TOOLCHAIN_BIN "C:/Danpianji/STM32CubeCLT_1.19.0/st-arm-clang/bin")
else()
    find_program(_STARM_CLANG starm-clang)
    if(_STARM_CLANG)
        get_filename_component(STARM_TOOLCHAIN_BIN "${_STARM_CLANG}" DIRECTORY)
    else()
        message(FATAL_ERROR "starm-clang not found. Set STARM_CLANG_DIR or add st-arm-clang/bin to PATH.")
    endif()
endif()

if(CMAKE_HOST_WIN32)
    set(_EXE_SUFFIX ".exe")
else()
    set(_EXE_SUFFIX "")
endif()

set(CMAKE_C_COMPILER   "${STARM_TOOLCHAIN_BIN}/starm-clang${_EXE_SUFFIX}")
set(CMAKE_CXX_COMPILER "${STARM_TOOLCHAIN_BIN}/starm-clang++${_EXE_SUFFIX}")
set(CMAKE_ASM_COMPILER "${STARM_TOOLCHAIN_BIN}/starm-clang${_EXE_SUFFIX}")
set(CMAKE_AR           "${STARM_TOOLCHAIN_BIN}/starm-ar${_EXE_SUFFIX}")
set(CMAKE_OBJCOPY      "${STARM_TOOLCHAIN_BIN}/starm-objcopy${_EXE_SUFFIX}")
set(CMAKE_OBJDUMP      "${STARM_TOOLCHAIN_BIN}/starm-objdump${_EXE_SUFFIX}")
set(CMAKE_SIZE         "${STARM_TOOLCHAIN_BIN}/starm-size${_EXE_SUFFIX}")

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Cortex-M3 flags (STM32F103RC)
set(CPU_FLAGS "-mcpu=cortex-m3 -mthumb -mfloat-abi=soft")

set(CMAKE_C_FLAGS_INIT   "${CPU_FLAGS} -ffunction-sections -fdata-sections -Wall")
set(CMAKE_CXX_FLAGS_INIT "${CPU_FLAGS} -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -Wall")
set(CMAKE_ASM_FLAGS_INIT "${CPU_FLAGS} -x assembler-with-cpp")

set(CMAKE_C_FLAGS_DEBUG_INIT          "-O0 -g3")
set(CMAKE_C_FLAGS_RELEASE_INIT        "-Oz -DNDEBUG")
set(CMAKE_C_FLAGS_RELWITHDEBINFO_INIT "-O2 -g3 -DNDEBUG")

set(CMAKE_EXE_LINKER_FLAGS_INIT
    "${CPU_FLAGS} -Wl,--gc-sections -Wl,--print-memory-usage"
)

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
