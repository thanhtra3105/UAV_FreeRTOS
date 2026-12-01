idf_component_register(
    SRCS "main.c" "src/icm20602.c" "src/qmc5883.c" "src/nrf24.c" "src/motor_pwm.c" "src/kalman.c" "src/pid_controller.c"
    INCLUDE_DIRS "." "inc" "src"
    PRIV_REQUIRES driver esp_timer esp_rom log)
