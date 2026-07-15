#ifndef CTRAJECTORY_CTRAJECTORY_H
#define CTRAJECTORY_CTRAJECTORY_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef CTRAJ_MAX_DOF
#define CTRAJ_MAX_DOF 16
#endif

#define CTRAJ_VERSION_MAJOR 0
#define CTRAJ_VERSION_MINOR 5
#define CTRAJ_VERSION_PATCH 0

typedef enum ctraj_result {
    CTRAJ_ERROR_INVALID_INPUT = -100,
    CTRAJ_ERROR_TRAJECTORY_DURATION = -101,
    CTRAJ_ERROR_NOT_PLANNED = -2,
    CTRAJ_ERROR = -1,
    CTRAJ_WORKING = 0,
    CTRAJ_FINISHED = 1
} ctraj_result_t;

typedef enum ctraj_calculation_mode {
    CTRAJ_MODE_DESKTOP = 0,
    CTRAJ_MODE_EMBEDDED = 1
} ctraj_calculation_mode_t;

typedef enum ctraj_control_interface {
    CTRAJ_CONTROL_POSITION = 0,
    CTRAJ_CONTROL_VELOCITY = 1
} ctraj_control_interface_t;

/*
 * constraint_samples 和 duration_search_iterations 设为 0 时，按照 mode
 * 自动选择。桌面模式默认 1024/60，单片机模式默认 128/24。
 */
typedef struct ctraj_config {
    ctraj_calculation_mode_t mode;
    unsigned int constraint_samples;
    unsigned int duration_search_iterations;
    double maximum_duration;
} ctraj_config_t;

typedef struct ctraj_input {
    size_t degrees_of_freedom;
    /* 位置模式为默认值；速度模式忽略 target_position 和 max_velocity。 */
    ctraj_control_interface_t control_interface;
    double current_position[CTRAJ_MAX_DOF];
    double current_velocity[CTRAJ_MAX_DOF];
    double current_acceleration[CTRAJ_MAX_DOF];
    double target_position[CTRAJ_MAX_DOF];
    double target_velocity[CTRAJ_MAX_DOF];
    double target_acceleration[CTRAJ_MAX_DOF];
    double max_velocity[CTRAJ_MAX_DOF];
    double max_acceleration[CTRAJ_MAX_DOF];
    double max_jerk[CTRAJ_MAX_DOF];
    int enabled[CTRAJ_MAX_DOF];
    double minimum_duration;
} ctraj_input_t;

typedef struct ctraj_output {
    size_t degrees_of_freedom;
    double new_position[CTRAJ_MAX_DOF];
    double new_velocity[CTRAJ_MAX_DOF];
    double new_acceleration[CTRAJ_MAX_DOF];
    double new_jerk[CTRAJ_MAX_DOF];
    double time;
    double duration;
    int new_calculation;
} ctraj_output_t;

/* 这些字段用于避免动态内存分配；应用程序不应直接修改。 */
typedef struct ctraj_axis_profile {
    int type;
    double start;
    double target;
    double start_velocity;
    double start_acceleration;
    double target_velocity;
    double target_acceleration;
    double direction;
    double jerk;
    double jerk_time;
    double acceleration_time;
    double cruise_time;
    double duration;
    double coefficient[6];
} ctraj_axis_profile_t;

typedef struct ctraj_generator {
    size_t degrees_of_freedom;
    double delta_time;
    double time;
    double duration;
    int planned;
    int multi_phase;
    double second_phase_start;
    ctraj_config_t config;
    ctraj_axis_profile_t axis[CTRAJ_MAX_DOF];
    ctraj_axis_profile_t second_axis[CTRAJ_MAX_DOF];
    ctraj_input_t planned_input;
} ctraj_generator_t;

void ctraj_input_init(ctraj_input_t* input, size_t degrees_of_freedom);
void ctraj_output_init(ctraj_output_t* output, size_t degrees_of_freedom);
void ctraj_config_init(ctraj_config_t* config);

ctraj_result_t ctraj_init(ctraj_generator_t* generator,
                          size_t degrees_of_freedom,
                          double delta_time);

ctraj_result_t ctraj_init_with_config(ctraj_generator_t* generator,
                                      size_t degrees_of_freedom,
                                      double delta_time,
                                      const ctraj_config_t* config);

ctraj_result_t ctraj_validate_input(const ctraj_generator_t* generator,
                                    const ctraj_input_t* input,
                                    char* error_message,
                                    size_t error_message_capacity);

ctraj_result_t ctraj_plan(ctraj_generator_t* generator,
                          const ctraj_input_t* input);

ctraj_result_t ctraj_sample(const ctraj_generator_t* generator,
                            double time,
                            ctraj_output_t* output);

ctraj_result_t ctraj_update(ctraj_generator_t* generator,
                            ctraj_output_t* output);

/*
 * 在线更新接口：目标、限制或实际当前状态改变时会自动重新规划。
 * 每个周期结束后应调用 ctraj_pass_output_to_input() 更新当前状态。
 */
ctraj_result_t ctraj_update_online(ctraj_generator_t* generator,
                                   const ctraj_input_t* input,
                                   ctraj_output_t* output);

void ctraj_pass_output_to_input(const ctraj_output_t* output,
                                ctraj_input_t* input);

double ctraj_get_duration(const ctraj_generator_t* generator);
const char* ctraj_result_string(ctraj_result_t result);

#ifdef __cplusplus
}
#endif

#endif
