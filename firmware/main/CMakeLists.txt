idf_component_register(
    SRCS "app_main.cpp" "../../driver/imu_mpu6050.cpp" "../../driver/motor_pwm.cpp"
         "../../driver/gpio.cpp" "../../driver/i2c.cpp"
         "../attitude_estimator.cpp"
         "../motor_mixer.cpp" "../tasks/task_mixer.cpp"
         "../tasks/task_manager.cpp"
         "../tasks/task_failsafe.cpp"
         "../tasks/task_network.cpp"
         "../tasks/task_pid.cpp"
         "../tasks/task_mpu6050.cpp" "../tasks/task_motor.cpp" "../tasks/task_attitude.cpp"
         "../tasks/attitude_processor.cpp" "../tasks/task_telemetry.cpp"
    INCLUDE_DIRS ".." "../../driver"
    REQUIRES freertos esp_driver_i2c esp_driver_gpio esp_driver_ledc esp_timer
             nvs_flash esp_wifi esp_event esp_netif esp_http_server bt
)
target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)

if(CONFIG_BT_ENABLED AND NOT CONFIG_BT_NIMBLE_ENABLED)
    message(FATAL_ERROR "The bundled Bluetooth subset supports only the NimBLE host")
endif()

if(CONFIG_QUAD_NETWORK_BLE)
    if(NOT CONFIG_BT_NIMBLE_ENABLED OR NOT CONFIG_BT_CONTROLLER_ENABLED)
        message(FATAL_ERROR "BLE control requires the NimBLE host and ESP32-C3 controller")
    endif()
    target_sources(${COMPONENT_LIB} PRIVATE "../network/network_ble.cpp")
else()
    target_sources(${COMPONENT_LIB} PRIVATE "../network/network_wifi.cpp")
    foreach(asset index.html app.js style.css)
        target_add_binary_data(${COMPONENT_LIB}
            "${CMAKE_CURRENT_LIST_DIR}/../../app_control/${asset}" BINARY)
    endforeach()
endif()
