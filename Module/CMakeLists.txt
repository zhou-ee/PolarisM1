add_library(IMUProduct OBJECT
        Application/imu_module.cpp
        Communication/imu_protocol.cpp
        Communication/imu_publisher.cpp
        IMU/imu_capture.cpp
        IMU/imu_fusion.cpp
)

target_include_directories(IMUProduct PUBLIC
        Application
        Communication
        Config
        IMU
)

target_link_libraries(IMUProduct PUBLIC PYRo)
