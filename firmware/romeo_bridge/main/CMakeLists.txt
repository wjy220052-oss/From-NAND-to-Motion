idf_component_register(SRCS "main.c" "bridge_core.c" "imu_bmi160.c" "motor.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_i2c esp_driver_uart esp_timer)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
if(DEFINED FTNM_MOTORS_ENABLED)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE FTNM_MOTORS_ENABLED=${FTNM_MOTORS_ENABLED})
endif()
