#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "motor.h"

#define pi 3.14159265358979323846


#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;
    float ti;
    float td;

    float set_point;
} PID_config_t;

typedef struct {
    float kp;
    float ti;
    float td;

    float set_point;
    float ref;

    float error1;
    float error2;
    float u1;
    float q0;
    float q1;
    float q2;
}PID_t;

esp_err_t PID_new(const PID_config_t *config, PID_t *ret_PID);
esp_err_t PID_set_ct(float kp, float ti, float td, PID_t *ret_PID, motor_t *ret_motor);
esp_err_t calculate_control_action(motor_t *ret_motor, PID_t *ret_PID, float kp_p,float tresh);
esp_err_t kill_PID(PID_t *ret_PID, motor_t *ret_motor);

#ifdef __cplusplus
}
#endif
