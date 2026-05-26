#include "PID.h"

static const char *TAGPID = "PID";

esp_err_t PID_new(const PID_config_t *config, PID_t *ret_PID){
    ret_PID->kp = config->kp;
    ret_PID->ti = config->ti;
    ret_PID->td = config->td;
    ret_PID->q0 = 0.0f;
    ret_PID->q1 = 0.0f;
    ret_PID->q2 = 0.0f;

    ret_PID->set_point = config->set_point;

    ret_PID->error1 = 0.0f;
    ret_PID->error2 = 0.0f;
    ret_PID->u1 = 0.0f;
    ret_PID->ref = 0.0f;

    return ESP_OK;
}

esp_err_t PID_set_ct(float kp, float ti, float td, PID_t *ret_PID, motor_t *ret_motor){
    ret_PID->kp = kp;
    ret_PID->ti = ti;
    ret_PID->td = td;
    float Ts = ret_motor->report_period_ms*0.001f;
    if(ret_PID->td != 0){
        ret_PID->q0 = ret_PID->kp*(1 + Ts/(2*ret_PID->ti) + ret_PID->td/Ts);
        ret_PID->q1 = -ret_PID->kp*(1 - Ts/(2*ret_PID->ti) + ret_PID->td*2/Ts);
        ret_PID->q2 = ret_PID->kp*ret_PID->td/Ts;
    } else {
        ret_PID->q0 = ret_PID->kp*(1 + Ts/(2*ret_PID->ti));
        ret_PID->q1 = -ret_PID->kp*(1 - Ts/(2*ret_PID->ti));
        ret_PID->q2 = 0.0f;
    }

    return ESP_OK;
}

esp_err_t calculate_control_action(motor_t *ret_motor, PID_t *ret_PID, float kp_p, float tresh){
    float error_position = (ret_PID->set_point - ret_motor->motor_position)/(ret_motor->limit);
    if(fabsf(error_position) < tresh ) {
        //ESP_ERROR_CHECK(kill_PID(ret_PID,ret_motor));
        ESP_ERROR_CHECK(motor_stop(ret_motor));
        vTaskDelay(pdMS_TO_TICKS(10));
    } 
    if(fabsf(error_position) > tresh){
        error_position = error_position*kp_p;

        //control action
        float u = ret_PID->q0*error_position + ret_PID->q1*ret_PID->error1 + ret_PID->q2*ret_PID->error2 + ret_PID->u1;
        /*if ((u > 0 && ret_PID->u1 < 0) || (u < 0 && ret_PID->u1 > 0)){
            ESP_ERROR_CHECK(motor_stop(ret_motor));
            vTaskDelay(pdMS_TO_TICKS(10));
        }*/
        if(u > 0){
            if(u > 1){
                if(ret_PID->u1 < 0.0f){
                   ESP_ERROR_CHECK(motor_stop(ret_motor)); 
                   vTaskDelay(pdMS_TO_TICKS(10));
                }
                ret_motor->duty_percent = 100.0f;
                u = 1.0f;
                ESP_ERROR_CHECK(motor_set_direction(ret_motor,1));
                ESP_ERROR_CHECK(motor_set_duty(ret_motor,ret_motor->duty_percent));
            }else {
                ret_motor->duty_percent = u*100;
                if(ret_PID->u1 < 0.0f){
                   ESP_ERROR_CHECK(motor_stop(ret_motor)); 
                   vTaskDelay(pdMS_TO_TICKS(10));
                }
                ESP_ERROR_CHECK(motor_set_direction(ret_motor,1));
                ESP_ERROR_CHECK(motor_set_duty(ret_motor,ret_motor->duty_percent));
            }
            ret_PID->u1 = u;
        }
        if(u < 0){
            if(u < -1){
                ret_motor->duty_percent = 100.0f;
                u = -1.0f;
                if(ret_PID->u1 > 0.0f){
                   ESP_ERROR_CHECK(motor_stop(ret_motor)); 
                   vTaskDelay(pdMS_TO_TICKS(10));
                }
                ESP_ERROR_CHECK(motor_set_direction(ret_motor,0));
                ESP_ERROR_CHECK(motor_set_duty(ret_motor,ret_motor->duty_percent));
            } else {
                ret_motor->duty_percent = u*-100;
                if(ret_PID->u1 > 0.0f){
                   ESP_ERROR_CHECK(motor_stop(ret_motor)); 
                   vTaskDelay(pdMS_TO_TICKS(10));
                }
                ESP_ERROR_CHECK(motor_set_direction(ret_motor,0));
                ESP_ERROR_CHECK(motor_set_duty(ret_motor,ret_motor->duty_percent));
            }
            ret_PID->u1 = u;
        }
        //ESP_LOGE(TAGPID, "control action: %f", u);
        //ESP_LOGE(TAGPID, "ERROR: %f", error_position);

        ret_PID->error2 = ret_PID->error1;
        ret_PID->error1 = error_position;

    }
    return ESP_OK; 
}

esp_err_t kill_PID(PID_t *ret_PID, motor_t *ret_motor){
    ret_PID->error2 = 0.0f;
    ret_PID->error1 = 0.0f;
    ret_PID->u1 = 0.0f;
    ESP_ERROR_CHECK(motor_stop(ret_motor));
    vTaskDelay(pdMS_TO_TICKS(10));

    return ESP_OK;
}
