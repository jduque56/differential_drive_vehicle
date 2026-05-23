#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <math.h>

#include "freertos/FreeRTOS.h" 
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/mcpwm_prelude.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"

#define pi 3.14159265358979323846

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int in1;
    int in2;
    int PWM;
    int encoderA;
    int encoderB;

    double PPR;
    double gear_ratio;
    int report_period_ms;
    float duty_percent;

    uint32_t PWM_freq;
    uint32_t PWM_resolution;
    int PWM_channel;

    int pcnt_lower_limit;
    int pcnt_upper_limit;
} motor_config_t;

typedef struct {
    int in1;
    int in2;
    int PWM;
    int encoderA;
    int encoderB;

    double PPR;
    double gear_ratio;
    int REPORT_PERIOD_MS;
    float duty_percent;

    uint32_t PWM_freq;
    uint32_t PWM_resolution;
    int PWM_channel;

    int pcnt_lower_limit;
    int pcnt_upper_limit;
    long int g_accumu_count;
    int g_last_pulse_count;
    pcnt_unit_handle_t pcnt_unit;
    mcpwm_cmpr_handle_t comparator;
    int TIMER_PERIOD_TICKS;

    double motor_rpm;
    double motor_position;
}motor_t;

esp_err_t motor_new(const motor_config_t *config, motor_t *ret_motor);
esp_err_t motor_set_duty(motor_t *ret_motor, float duty_percent);
esp_err_t motor_set_direction(motor_t *ret_motor, bool dir);
esp_err_t motor_stop(motor_t *ret_motor);

#ifdef __cplusplus
}
#endif
