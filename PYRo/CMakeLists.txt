cmake_minimum_required(VERSION 3.22)

add_library(PYRo OBJECT)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

target_sources(PYRo PRIVATE
        # --- Core ---
        Core/Memory/pyro_core_mem.cpp

        # --- Peripheral ---
        Peripheral/DWT/pyro_dwt_drv.cpp

        # --- Algorithm ---
        Algorithm/Matrix/pyro_algo_matrix.cpp
        Algorithm/VQF/pyro_algo_vqf_eskf.cpp

        # --- IMU ---
        Component/IMU/imu_base_drv.cpp
        Component/IMU/lsm6dsv16x/lsm6dsv16x_drv.cpp
        Device/lsm6dsv16x/lsm6dsv16x_middleware.cpp
)

target_include_directories(PYRo PUBLIC
        Core/Def
        Core/Memory
        Peripheral/DWT
        Algorithm/Matrix
        Algorithm/KF
        Algorithm/Butterworth
        Algorithm/VQF
        Component/IMU
        Component/IMU/lsm6dsv16x
        Device
        Device/lsm6dsv16x
)

target_link_libraries(PYRo PUBLIC stm32cubemx CMSISDSP)

target_compile_definitions(PYRo PUBLIC PYRO_DISABLE_FINITE_CHECKS)

set(PYRO_ALGO_SOURCES
        ${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/Matrix/pyro_algo_matrix.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/VQF/pyro_algo_vqf_eskf.cpp)

set_source_files_properties(${PYRO_ALGO_SOURCES} PROPERTIES
        COMPILE_OPTIONS "$<$<CONFIG:Debug>:-O2>")
