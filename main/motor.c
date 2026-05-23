#include "motor.h"
#include <inttypes.h>

static const char *TAGconf = "encoder_sim";
static const char *TAGPCNT = "encoder_sim";
static const char *TAGPWM = "encoder_sim";
static const char *TAGcount = "encoder_sim";

static void report_loop_cb(void *args)
{

    motor_t *motor = (motor_t *)args;
    int cur_pulse_count = 0;
    pcnt_unit_get_count(motor->pcnt_unit, &cur_pulse_count);
    if (cur_pulse_count != motor->g_last_pulse_count){
        motor->g_accumu_count += cur_pulse_count;
    }
    int delta = cur_pulse_count - motor->g_last_pulse_count;
    motor->g_last_pulse_count = cur_pulse_count;

    int rpm_motor = (((float)delta/motor->PPR)*60.0f)/(motor->REPORT_PERIOD_MS*0.001f);
    motor->motor_rpm = (rpm_motor/motor->gear_ratio)*(2*pi/60); //! rad/s, must change variable name when possible

    motor->motor_position = ((float)motor->g_accumu_count/(motor->PPR*motor->gear_ratio))*360.0f;
    const char *dir = (delta > 0) ? "ADELANTE" : (delta < 0) ? "ATRAS" : "DETENIDO";
    /*ESP_LOGI(TAGcount,
             "Delta: %4d | Dir: %s | Acumulado: %d | RPM motor: %d | RPM salida: %d",
             delta, dir, cur_pulse_count, rpm_motor, motor->motor_rpm);*/
}

esp_err_t motor_new(const motor_config_t *config, motor_t *ret_motor){
    if (config == NULL || ret_motor == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    ret_motor->in1 = config->in1;
    ret_motor->in2 = config->in2;
    ret_motor->PWM = config->PWM;
    ret_motor->encoderA = config->encoderA;
    ret_motor->encoderB = config->encoderB;

    ret_motor->PPR = config->PPR;
    ret_motor->gear_ratio = config->gear_ratio;
    ret_motor->REPORT_PERIOD_MS = config->report_period_ms;
    ret_motor->duty_percent = config->duty_percent;

    ret_motor->PWM_freq = config->PWM_freq;
    ret_motor->PWM_resolution = config->PWM_resolution;
    ret_motor->PWM_channel = config->PWM_channel;

    ret_motor->pcnt_lower_limit = config->pcnt_lower_limit;
    ret_motor->pcnt_upper_limit = config->pcnt_upper_limit;

    ret_motor->g_accumu_count = 0;
    ret_motor->g_last_pulse_count = 0;

    ret_motor->TIMER_PERIOD_TICKS = ret_motor->PWM_resolution / ret_motor->PWM_freq;

    ret_motor->motor_rpm = 0;
    ret_motor->motor_position = 0;
    ESP_LOGI(TAGconf, "Motor initialized with config");

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << ret_motor->in1) | (1ULL << ret_motor->in2),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    ESP_LOGI(TAGPWM, "timer MCPWM");
    mcpwm_timer_handle_t timer = NULL;
    mcpwm_timer_config_t timer_config = {
        .group_id = ret_motor->PWM_channel,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = ret_motor->PWM_resolution,
        .period_ticks = ret_motor->TIMER_PERIOD_TICKS,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &timer));

    mcpwm_oper_handle_t oper = NULL;
    mcpwm_operator_config_t oper_config = { .group_id = ret_motor->PWM_channel };
    ESP_ERROR_CHECK(mcpwm_new_operator(&oper_config, &oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));

    mcpwm_cmpr_handle_t cmp = NULL;
    mcpwm_comparator_config_t cmp_config = {
        .flags.update_cmp_on_tez = true,
    };
    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &cmp_config, &cmp));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmp, ret_motor->TIMER_PERIOD_TICKS / 2)); // tick 1000
    ret_motor->comparator = cmp;

    mcpwm_gen_handle_t gen = NULL;
    mcpwm_generator_config_t gen_a_cfg = { .gen_gpio_num = ret_motor->PWM };
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &gen_a_cfg, &gen));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen,
    MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen,
    MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmp, MCPWM_GEN_ACTION_LOW)));

    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
    
    ESP_LOGI(TAGPWM, "MCPWM OK: PWM=GPIO%d@ %" PRIu32 "Hz", ret_motor->PWM, ret_motor->PWM_freq);
    ESP_LOGI(TAGPCNT, "PCNT unit");
    pcnt_unit_handle_t pcnt_unit = NULL;
    pcnt_unit_config_t unit_config = {
        .high_limit = ret_motor->pcnt_upper_limit,
        .low_limit  = ret_motor->pcnt_lower_limit,
        .intr_priority = 0,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &pcnt_unit));
    ret_motor->pcnt_unit = pcnt_unit;

    pcnt_glitch_filter_config_t filter_cfg = { .max_glitch_ns = 100 };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(pcnt_unit, &filter_cfg));

    //Channel A
    ESP_LOGI(TAGPCNT, "PCNT unit enc a");
    pcnt_channel_handle_t pcnt_chan_a = NULL;
    pcnt_chan_config_t chan_a_cfg = {
        .edge_gpio_num  = ret_motor->encoderA,
        .level_gpio_num = ret_motor->encoderB,
    };
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_a_cfg, &pcnt_chan_a));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_a,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_a,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    //Channel B
    ESP_LOGI(TAGPCNT, "PCNT unit enc b");
    pcnt_channel_handle_t pcnt_chan_b = NULL;
    pcnt_chan_config_t chan_b_cfg = {
        .edge_gpio_num  = ret_motor->encoderB,
        .level_gpio_num = ret_motor->encoderA,
    };
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_b_cfg, &pcnt_chan_b));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_b,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_b,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    /*
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(pcnt_unit,  PCNT_HIGH_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(pcnt_unit,  PCNT_LOW_LIMIT));
    pcnt_event_callbacks_t pcnt_cbs = { .on_reach = pcnt_on_reach };
    ESP_ERROR_CHECK(pcnt_unit_register_event_callbacks(pcnt_unit, &pcnt_cbs, &g_accumu_count));
    */
    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(pcnt_unit));
    ESP_LOGI(TAGPCNT, "PCNT OK: A=GPIO%d, B=GPIO%d", ret_motor->encoderA, ret_motor->encoderB);

    // =========================================================
    // 5. Timer de reporte cada 100ms
    // =========================================================
    esp_timer_handle_t report_timer = NULL;
    const esp_timer_create_args_t report_args = {
        .callback = report_loop_cb,
        .arg      = ret_motor,
        .name     = "report",
    };
    ESP_ERROR_CHECK(esp_timer_create(&report_args, &report_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(report_timer, ret_motor->REPORT_PERIOD_MS * 1000));

    return ESP_OK;

}

esp_err_t motor_set_duty(motor_t *ret_motor, float duty_percent)
{
    if (ret_motor == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (duty_percent < 0.0f) {
        duty_percent = 0.0f;
    }
    if (duty_percent > 100.0f) {
        duty_percent = 100.0f;
    }

    uint32_t compare_ticks = (uint32_t)((duty_percent / 100.0f) * ret_motor->TIMER_PERIOD_TICKS);

    if (compare_ticks > ret_motor->TIMER_PERIOD_TICKS) {
        compare_ticks = ret_motor->TIMER_PERIOD_TICKS;
    }

    return mcpwm_comparator_set_compare_value(ret_motor->comparator, compare_ticks);
}

esp_err_t motor_set_direction(motor_t *ret_motor, bool dir)
{
    if (ret_motor == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (dir){
        gpio_set_level(ret_motor->in1, 1);
        gpio_set_level(ret_motor->in2, 0);
        return ESP_OK;
    }else{
        gpio_set_level(ret_motor->in1, 0);
        gpio_set_level(ret_motor->in2, 1);
        return ESP_OK;
    }
}

esp_err_t motor_stop(motor_t *ret_motor)
{
    if (ret_motor == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_set_level(ret_motor->in1, 0);
    gpio_set_level(ret_motor->in2, 0);
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(ret_motor->comparator, 0));
    ret_motor->duty_percent = 0.0f;

    return ESP_OK;
}
