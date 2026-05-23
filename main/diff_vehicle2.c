#include <string.h>
#include <stdio.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"

#include <uros_network_interfaces.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/joint_state.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include "motor.h"

#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#include <rmw_microros/rmw_microros.h>
#endif

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Aborting.\n",__LINE__,(int)temp_rc); vTaskDelete(NULL);}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Continuing.\n",__LINE__,(int)temp_rc);}}

static const char *TAGUROS = "UROS_APP";

motor_t motor2;
motor_t motor1;

rcl_publisher_t publisher;
rcl_subscription_t subscriber;
sensor_msgs__msg__JointState joint_state_msg;
geometry_msgs__msg__Twist cmd_vel_msg;

int messageID = 0;

void cmd_vel_callback(const void * msgin)
{
    const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;


    float linearx = msg->linear.x;
    float angularz = msg->angular.z;
    float w_left = (1.0f/0.021f)*linearx - (0.07f/0.021f)*angularz;
    float w_right = (1.0f/0.021f)*linearx + (0.07f/0.021f)*angularz;
    if (w_left == 0.0f && w_right == 0.0f) {
        ESP_ERROR_CHECK(motor_stop(&motor1));
        ESP_ERROR_CHECK(motor_stop(&motor2));
        return;
    }

    // Motor izquierdo
    if (w_left >= 0.0f) {
        ESP_ERROR_CHECK(motor_set_direction(&motor1, 0));
    } else {
        ESP_ERROR_CHECK(motor_set_direction(&motor1, 1));
    }

    // Motor derecho
    if (w_right >= 0.0f) {
        ESP_ERROR_CHECK(motor_set_direction(&motor2, 1));
    } else {
        ESP_ERROR_CHECK(motor_set_direction(&motor2, 0));
    }


    float duty_left  = fabsf(w_left)  / 20.944f * 100.0f;
    float duty_right = fabsf(w_right) / 20.944f * 100.0f;

    if (duty_left > 100.0f) {
        duty_left = 100.0f;
    }

    if (duty_right > 100.0f) {
        duty_right = 100.0f;
    }

    if (w_left != 0.0f && w_right != 0.0f){
        ESP_ERROR_CHECK(motor_set_duty(&motor1, duty_left));
        ESP_ERROR_CHECK(motor_set_duty(&motor2, duty_right));
    }


/*
    float linearx = msg->linear.x*100.0f;
    float angularz = msg->angular.z*100.0f;

    if(msg->linear.x > 0.0f && msg->angular.z == 0.0f){
        ESP_ERROR_CHECK(motor_stop(&motor1));
        ESP_ERROR_CHECK(motor_stop(&motor2));
        vTaskDelay(pdMS_TO_TICKS(1000)); // Pequeña pausa para asegurar que los motores se detengan antes de cambiar la dirección
        ESP_ERROR_CHECK(motor_set_direction(&motor1, 0));
        ESP_ERROR_CHECK(motor_set_direction(&motor2, 1));

        if(msg->linear.x > 1.0f){
             ESP_ERROR_CHECK(motor_set_duty(&motor1, 100.0f));
             ESP_ERROR_CHECK(motor_set_duty(&motor2, 100.0f));
        } else {
           ESP_ERROR_CHECK(motor_set_duty(&motor1, linearx));
            ESP_ERROR_CHECK(motor_set_duty(&motor2, linearx)); 
        }
    } else if(msg->linear.x < 0.0f && msg->angular.z == 0.0f){
        ESP_ERROR_CHECK(motor_stop(&motor1));
        ESP_ERROR_CHECK(motor_stop(&motor2));
        vTaskDelay(pdMS_TO_TICKS(1000)); // Pequeña pausa para asegurar que los motores se detengan antes de cambiar la dirección

        ESP_ERROR_CHECK(motor_set_direction(&motor1, 1));
        ESP_ERROR_CHECK(motor_set_direction(&motor2, 0));
        if(msg->linear.x < -1.0f){
             ESP_ERROR_CHECK(motor_set_duty(&motor1, 100.0f));
             ESP_ERROR_CHECK(motor_set_duty(&motor2, 100.0f));
        } else {
           ESP_ERROR_CHECK(motor_set_duty(&motor1, linearx*-1.0f));
            ESP_ERROR_CHECK(motor_set_duty(&motor2, linearx*-1.0f)); 
        }
    } else if (msg->angular.z > 0.0f && msg->linear.x == 0.0f){
        ESP_ERROR_CHECK(motor_stop(&motor1));
        ESP_ERROR_CHECK(motor_stop(&motor2));
        vTaskDelay(pdMS_TO_TICKS(1000)); // Pequeña pausa para asegurar que los motores se detengan antes de cambiar la dirección

        ESP_ERROR_CHECK(motor_set_direction(&motor1, 0));
        ESP_ERROR_CHECK(motor_set_direction(&motor2, 0));
        if(msg->angular.z > 1.0f){
             ESP_ERROR_CHECK(motor_set_duty(&motor1, 100.0f));
             ESP_ERROR_CHECK(motor_set_duty(&motor2, 100.0f));
        } else {
            ESP_ERROR_CHECK(motor_set_duty(&motor1, angularz));
            ESP_ERROR_CHECK(motor_set_duty(&motor2, angularz));
        }
    } else if (msg->angular.z < 0.0f && msg->linear.x == 0.0f){
        ESP_ERROR_CHECK(motor_stop(&motor1));
        ESP_ERROR_CHECK(motor_stop(&motor2));
        vTaskDelay(pdMS_TO_TICKS(1000)); // Pequeña pausa para asegurar que los motores se detengan antes de cambiar la dirección

        ESP_ERROR_CHECK(motor_set_direction(&motor1, 1));
        ESP_ERROR_CHECK(motor_set_direction(&motor2, 1));

        if(msg->angular.z < -1.0f){
             ESP_ERROR_CHECK(motor_set_duty(&motor1, 100.0f));
             ESP_ERROR_CHECK(motor_set_duty(&motor2, 100.0f));
        } else {
            ESP_ERROR_CHECK(motor_set_duty(&motor1, angularz*-1.0f));
            ESP_ERROR_CHECK(motor_set_duty(&motor2, angularz*-1.0f));
        }
    } else{
        ESP_ERROR_CHECK(motor_stop(&motor1));
        ESP_ERROR_CHECK(motor_stop(&motor2));
        vTaskDelay(pdMS_TO_TICKS(1000)); // Pequeña pausa para asegurar que los motores se detengan antes de cambiar la dirección

    }
    */
    

}

void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
    (void) last_call_time;

    joint_state_msg.position.data[0] = motor1.motor_position;
    joint_state_msg.position.data[1] = motor2.motor_position;

    joint_state_msg.velocity.data[0] = motor1.motor_rpm;
    joint_state_msg.velocity.data[1] = motor2.motor_rpm;

    if (timer != NULL) {
        RCSOFTCHECK(rcl_publish(&publisher, &joint_state_msg, NULL));
       // ESP_LOGI(TAGUROS, "Published JointState #%d", messageID);
        //messageID++;
    }
}

void micro_ros_task(void * arg)
{
    (void)arg;

    ESP_LOGI(TAGUROS, "micro_ros_task start");

    // joint state configuration
    sensor_msgs__msg__JointState__init(&joint_state_msg);
    ESP_LOGI(TAGUROS, "JointState init ok");

    joint_state_msg.name.data = malloc(2 * sizeof(rosidl_runtime_c__String));
    joint_state_msg.name.size = 2;
    joint_state_msg.name.capacity = 2;
    for (size_t i = 0; i < 2; i++) {
        rosidl_runtime_c__String__init(&joint_state_msg.name.data[i]);
    }
    ESP_LOGI(TAGUROS, "JointState name memory ok");

    joint_state_msg.position.data = malloc(2 * sizeof(double));
    joint_state_msg.position.size = 2;
    joint_state_msg.position.capacity = 2;
    ESP_LOGI(TAGUROS, "JointState position memory ok");

    joint_state_msg.velocity.data = malloc(2 * sizeof(double));
    joint_state_msg.velocity.size = 2;
    joint_state_msg.velocity.capacity = 2;
    ESP_LOGI(TAGUROS, "JointState velocity memory ok");

    joint_state_msg.effort.data = NULL;
    joint_state_msg.effort.size = 0;
    joint_state_msg.effort.capacity = 0;
    ESP_LOGI(TAGUROS, "JointState effort empty ok");

    rosidl_runtime_c__String__assign(&joint_state_msg.name.data[0], "left_wheel");
    rosidl_runtime_c__String__assign(&joint_state_msg.name.data[1], "right_wheel");
    ESP_LOGI(TAGUROS, "JointState names assigned");

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;

    // Create init_options
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    ESP_LOGI(TAGUROS, "rcl_init_options_init ok");

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
    rmw_init_options_t * rmw_options = rcl_init_options_get_rmw_init_options(&init_options);

    RCCHECK(rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));
    ESP_LOGI(TAGUROS, "UDP agent configured: %s:%s", CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
#endif

    // Setup support structure
    RCCHECK(rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator));
    ESP_LOGI(TAGUROS, "rclc_support_init_with_options ok");

    // Create node
    rcl_node_t node = rcl_get_zero_initialized_node();
    RCCHECK(rclc_node_init_default(&node, "joint_state_node", "", &support));
    ESP_LOGI(TAGUROS, "Node init ok");

    // Create publisher
    RCCHECK(rclc_publisher_init_default(
        &publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
        "joint_states"));
    ESP_LOGI(TAGUROS, "Publisher init ok");

    // Create subscriber
    RCCHECK(rclc_subscription_init_default(
        &subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "/cmd_vel"));
    ESP_LOGI(TAGUROS, "Subscriber init ok");

    // Create timer
    rcl_timer_t timer = rcl_get_zero_initialized_timer();
    const unsigned int timer_timeout = 100;
    RCCHECK(rclc_timer_init_default2(
        &timer,
        &support,
        RCL_MS_TO_NS(timer_timeout),
        timer_callback,
        true));
    ESP_LOGI(TAGUROS, "Timer init ok");

    // Create executor
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
    ESP_LOGI(TAGUROS, "Executor init ok");

    unsigned int rcl_wait_timeout = 1000;
    RCCHECK(rclc_executor_set_timeout(&executor, RCL_MS_TO_NS(rcl_wait_timeout)));
    ESP_LOGI(TAGUROS, "Executor timeout set ok");

    // Add timer and subscriber to executor
    RCCHECK(rclc_executor_add_timer(&executor, &timer));
    ESP_LOGI(TAGUROS, "Timer added to executor");

    RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA));
    ESP_LOGI(TAGUROS, "Subscription added to executor");

    messageID = 0;
    ESP_LOGI(TAGUROS, "Entering executor loop");

    while (1) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    RCCHECK(rcl_subscription_fini(&subscriber, &node));
    RCCHECK(rcl_publisher_fini(&publisher, &node));
    RCCHECK(rcl_node_fini(&node));

    vTaskDelete(NULL);
}

void app_main(void)
{
    ESP_LOGI(TAGUROS, "app_main start");

    motor_config_t motor_config = {
        .in1 = 18,
        .in2 = 5,
        .PWM = 19,
        .encoderA = 26,
        .encoderB = 25,

        .PPR = 64.0f,
        .gear_ratio = 50.0f,
        .report_period_ms = 10,
        .duty_percent = 0.0f,

        .PWM_freq = 1000,
        .PWM_resolution = 1000000,
        .PWM_channel = 0,

        .pcnt_lower_limit = -10000,
        .pcnt_upper_limit = 10000
    };

    ESP_LOGI(TAGUROS, "Creating motor1");
    ESP_ERROR_CHECK(motor_new(&motor_config, &motor1));
    ESP_LOGI(TAGUROS, "motor1 ok");

    motor_config_t motor_config2 = {
        .in1 = 16,
        .in2 = 4,
        .PWM = 2,
        .encoderA = 33,
        .encoderB = 32,

        .PPR = 64.0f,
        .gear_ratio = 50.0f,
        .report_period_ms = 10,
        .duty_percent = 0.0f,

        .PWM_freq = 1000,
        .PWM_resolution = 1000000,
        .PWM_channel = 1,

        .pcnt_lower_limit = -10000,
        .pcnt_upper_limit = 10000
    };

    ESP_LOGI(TAGUROS, "Creating motor2");
    ESP_ERROR_CHECK(motor_new(&motor_config2, &motor2));
    ESP_LOGI(TAGUROS, "motor2 ok");

#if defined(CONFIG_MICRO_ROS_ESP_NETIF_WLAN) || defined(CONFIG_MICRO_ROS_ESP_NETIF_ENET)
    ESP_LOGI(TAGUROS, "Initializing network interface");
    ESP_ERROR_CHECK(uros_network_interface_initialize());
    ESP_LOGI(TAGUROS, "Network interface ok");
#endif

    ESP_LOGI(TAGUROS, "Creating micro_ros_task");
    xTaskCreate(
        micro_ros_task,
        "uros_task",
        8192,
        NULL,
        5,
        NULL
    );
    ESP_LOGI(TAGUROS, "micro_ros_task created");
}
