include("${CMAKE_CURRENT_LIST_DIR}/../CubeMX/cmake/gcc-arm-none-eabi.cmake")

# Use gcc-ar / gcc-ranlib so static libraries (e.g. CMSISDSP) index LTO objects.
set(CMAKE_AR ${TOOLCHAIN_PREFIX}gcc-ar CACHE FILEPATH "" FORCE)
set(CMAKE_RANLIB ${TOOLCHAIN_PREFIX}gcc-ranlib CACHE FILEPATH "" FORCE)
set(CMAKE_C_COMPILER_AR ${TOOLCHAIN_PREFIX}gcc-ar CACHE FILEPATH "" FORCE)
set(CMAKE_C_COMPILER_RANLIB ${TOOLCHAIN_PREFIX}gcc-ranlib CACHE FILEPATH "" FORCE)
set(CMAKE_CXX_COMPILER_AR ${TOOLCHAIN_PREFIX}gcc-ar CACHE FILEPATH "" FORCE)
set(CMAKE_CXX_COMPILER_RANLIB ${TOOLCHAIN_PREFIX}gcc-ranlib CACHE FILEPATH "" FORCE)

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fno-math-errno")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fno-math-errno")
set(CMAKE_C_FLAGS_MINSIZEREL "-Os -DNDEBUG -flto=auto")
set(CMAKE_CXX_FLAGS_MINSIZEREL "-Os -DNDEBUG -flto=auto")
set(CMAKE_C_FLAGS_RELEASE "-Os -g0 -flto=auto")
set(CMAKE_CXX_FLAGS_RELEASE "-Os -g0 -flto=auto")

get_filename_component(IMU_MODULE_LINKER_SCRIPT
    "${CMAKE_CURRENT_LIST_DIR}/../CubeMX/STM32G431xx_FLASH.ld" ABSOLUTE)
set(CMAKE_EXE_LINKER_FLAGS
    "${TARGET_FLAGS} -T \"${IMU_MODULE_LINKER_SCRIPT}\" --specs=nano.specs -Wl,-Map=${CMAKE_PROJECT_NAME}.map -Wl,--gc-sections -Wl,--print-memory-usage")
set(CMAKE_EXE_LINKER_FLAGS_MINSIZEREL "-Os -flto=auto")
set(CMAKE_EXE_LINKER_FLAGS_RELEASE "-Os -flto=auto")
