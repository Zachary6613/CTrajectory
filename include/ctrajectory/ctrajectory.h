#ifndef CTRAJECTORY_CTRAJECTORY_H
#define CTRAJECTORY_CTRAJECTORY_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef CTRAJ_MAX_DOF
#define CTRAJ_MAX_DOF 16
#endif

/*
 * 数值精度由构建系统统一选择。直接使用编译器时，可通过
 * -DCTRAJ_REAL_IS_FLOAT=0 选择 double；默认使用 float。
 */
#ifndef CTRAJ_REAL_IS_FLOAT
#define CTRAJ_REAL_IS_FLOAT 1
#endif

#if CTRAJ_REAL_IS_FLOAT
typedef float ctraj_real_t;
#else
typedef double ctraj_real_t;
#endif

#define CTRAJ_REAL(value) ((ctraj_real_t)(value))

#define CTRAJ_VERSION_MAJOR 0
#define CTRAJ_VERSION_MINOR 7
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

typedef enum ctraj_position_profile {
    CTRAJ_POSITION_PROFILE_S_CURVE = 0,
    CTRAJ_POSITION_PROFILE_TRAPEZOIDAL = 1
} ctraj_position_profile_t;

typedef enum ctraj_velocity_profile {
    CTRAJ_VELOCITY_PROFILE_POLYNOMIAL = 0,
    CTRAJ_VELOCITY_PROFILE_LINEAR = 1
} ctraj_velocity_profile_t;

/*
 * constraint_samples 和 duration_search_iterations 设为 0 时，按照 mode
 * 自动选择。桌面模式默认 1024/60，单片机模式默认 128/24。
 */
typedef struct ctraj_config {
    ctraj_calculation_mode_t mode;
    unsigned int constraint_samples;
    unsigned int duration_search_iterations;
    ctraj_real_t maximum_duration;
} ctraj_config_t;

typedef struct ctraj_input {
    size_t degrees_of_freedom;
    /* 位置模式为默认值；速度模式忽略 target_position 和 max_velocity。 */
    ctraj_control_interface_t control_interface;
    /* 用于位置控制；默认使用限 jerk 的 S 曲线。 */
    ctraj_position_profile_t position_profile;
    /* 仅用于速度控制；默认使用限制 jerk 的三次速度多项式。 */
    ctraj_velocity_profile_t velocity_profile;
    ctraj_real_t current_position[CTRAJ_MAX_DOF];
    ctraj_real_t current_velocity[CTRAJ_MAX_DOF];
    ctraj_real_t current_acceleration[CTRAJ_MAX_DOF];
    ctraj_real_t target_position[CTRAJ_MAX_DOF];
    ctraj_real_t target_velocity[CTRAJ_MAX_DOF];
    ctraj_real_t target_acceleration[CTRAJ_MAX_DOF];
    ctraj_real_t max_velocity[CTRAJ_MAX_DOF];
    ctraj_real_t max_acceleration[CTRAJ_MAX_DOF];
    ctraj_real_t max_jerk[CTRAJ_MAX_DOF];
    int enabled[CTRAJ_MAX_DOF];
    ctraj_real_t minimum_duration;
} ctraj_input_t;

typedef struct ctraj_output {
    size_t degrees_of_freedom;
    ctraj_real_t new_position[CTRAJ_MAX_DOF];
    ctraj_real_t new_velocity[CTRAJ_MAX_DOF];
    ctraj_real_t new_acceleration[CTRAJ_MAX_DOF];
    ctraj_real_t new_jerk[CTRAJ_MAX_DOF];
    ctraj_real_t time;
    ctraj_real_t duration;
    int new_calculation;
} ctraj_output_t;

/* 这些字段用于避免动态内存分配；应用程序不应直接修改。 */
typedef struct ctraj_axis_profile {
    int type;
    ctraj_real_t start;
    ctraj_real_t target;
    ctraj_real_t start_velocity;
    ctraj_real_t start_acceleration;
    ctraj_real_t target_velocity;
    ctraj_real_t target_acceleration;
    ctraj_real_t direction;
    ctraj_real_t jerk;
    ctraj_real_t acceleration;
    ctraj_real_t jerk_time;
    ctraj_real_t acceleration_time;
    ctraj_real_t cruise_time;
    ctraj_real_t duration;
    ctraj_real_t coefficient[6];
} ctraj_axis_profile_t;

typedef struct ctraj_generator {
    size_t degrees_of_freedom;
    ctraj_real_t delta_time;
    ctraj_real_t time;
    ctraj_real_t duration;
    unsigned long update_count;
    int planned;
    int multi_phase;
    ctraj_real_t second_phase_start;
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
                          ctraj_real_t delta_time);

ctraj_result_t ctraj_init_with_config(ctraj_generator_t* generator,
                                      size_t degrees_of_freedom,
                                      ctraj_real_t delta_time,
                                      const ctraj_config_t* config);

ctraj_result_t ctraj_validate_input(const ctraj_generator_t* generator,
                                    const ctraj_input_t* input,
                                    char* error_message,
                                    size_t error_message_capacity);

ctraj_result_t ctraj_plan(ctraj_generator_t* generator,
                          const ctraj_input_t* input);

ctraj_result_t ctraj_sample(const ctraj_generator_t* generator,
                            ctraj_real_t time,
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

ctraj_real_t ctraj_get_duration(const ctraj_generator_t* generator);
const char* ctraj_result_string(ctraj_result_t result);

#ifdef __cplusplus
}
#endif

#endif
