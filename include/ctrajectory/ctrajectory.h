#ifndef CTRAJECTORY_CTRAJECTORY_H
#define CTRAJECTORY_CTRAJECTORY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------
 * 用户配置
 *
 * 使用 CMake 时无需修改这里。直接把源码加入 MCU 工程时，通常只需修改：
 *   CTRAJ_REAL_TYPE
 *   CTRAJ_MAX_DOF
 * ------------------------------------------------------------------------- */

#define CTRAJ_REAL_TYPE_FLOAT  1
#define CTRAJ_REAL_TYPE_DOUBLE 2
#define CTRAJ_REAL_TYPE_INT32  3

#ifndef CTRAJ_MAX_DOF
#define CTRAJ_MAX_DOF 16
#endif

/* 直接加入源码的工程只需修改下面这一项；CMake 会从命令行覆盖它。 */
#ifndef CTRAJ_REAL_TYPE
#define CTRAJ_REAL_TYPE CTRAJ_REAL_TYPE_INT32
#endif

/* -------------------------------------------------------------------------
 * 配置校验和只读派生宏：以下内容不需要手动修改。
 * ------------------------------------------------------------------------- */

#if CTRAJ_REAL_TYPE != CTRAJ_REAL_TYPE_FLOAT \
    && CTRAJ_REAL_TYPE != CTRAJ_REAL_TYPE_DOUBLE \
    && CTRAJ_REAL_TYPE != CTRAJ_REAL_TYPE_INT32
#error "CTRAJ_REAL_TYPE must be FLOAT, DOUBLE or INT32"
#endif

#if CTRAJ_MAX_DOF < 1
#error "CTRAJ_MAX_DOF must be at least 1"
#endif

#ifdef CTRAJ_REAL_IS_FLOAT
#undef CTRAJ_REAL_IS_FLOAT
#endif
#ifdef CTRAJ_REAL_IS_FIXED
#undef CTRAJ_REAL_IS_FIXED
#endif
#define CTRAJ_REAL_IS_FLOAT \
    (CTRAJ_REAL_TYPE == CTRAJ_REAL_TYPE_FLOAT)
#define CTRAJ_REAL_IS_FIXED \
    (CTRAJ_REAL_TYPE == CTRAJ_REAL_TYPE_INT32)

/* -------------------------------------------------------------------------
 * 公共数值和时间类型
 * ------------------------------------------------------------------------- */

#if CTRAJ_REAL_TYPE == CTRAJ_REAL_TYPE_INT32
/* INT32：运动量为普通整数；时间为 0.1 ms tick。 */
typedef int32_t ctraj_real_t;
typedef uint32_t ctraj_time_t;
typedef int64_t ctraj_coefficient_t;
#define CTRAJ_TICKS_PER_SECOND UINT32_C(10000)
#define CTRAJ_REAL(value) ((ctraj_real_t)(value))
#define CTRAJ_FROM_INT(value) ((ctraj_real_t)(value))
#define CTRAJ_TO_INT(value) ((int32_t)(value))
#define CTRAJ_TO_DOUBLE(value) ((double)(value))
#define CTRAJ_TIME_TICKS(value) ((ctraj_time_t)(value))
#define CTRAJ_TIME_MS(value) ((ctraj_time_t)(value) * UINT32_C(10))
#define CTRAJ_TIME_SECONDS(value) ((ctraj_time_t)(value) * UINT32_C(10000))
#define CTRAJ_TIME_TO_SECONDS(value) ((double)(value) / 10000.0)
#elif CTRAJ_REAL_TYPE == CTRAJ_REAL_TYPE_FLOAT
/* FLOAT：运动量允许小数；时间单位为秒。 */
typedef float ctraj_real_t;
typedef float ctraj_time_t;
typedef float ctraj_coefficient_t;
#define CTRAJ_REAL(value) ((ctraj_real_t)(value))
#define CTRAJ_FROM_INT(value) ((ctraj_real_t)(value))
#define CTRAJ_TO_INT(value) ((int32_t)(value))
#define CTRAJ_TO_DOUBLE(value) ((double)(value))
#define CTRAJ_TIME_TICKS(value) ((ctraj_time_t)(value) / CTRAJ_REAL(10000.0))
#define CTRAJ_TIME_MS(value) ((ctraj_time_t)(value) / CTRAJ_REAL(1000.0))
#define CTRAJ_TIME_SECONDS(value) ((ctraj_time_t)(value))
#define CTRAJ_TIME_TO_SECONDS(value) ((double)(value))
#else
/* DOUBLE：运动量允许小数；时间单位为秒。 */
typedef double ctraj_real_t;
typedef double ctraj_time_t;
typedef double ctraj_coefficient_t;
#define CTRAJ_REAL(value) ((ctraj_real_t)(value))
#define CTRAJ_FROM_INT(value) ((ctraj_real_t)(value))
#define CTRAJ_TO_INT(value) ((int32_t)(value))
#define CTRAJ_TO_DOUBLE(value) ((double)(value))
#define CTRAJ_TIME_TICKS(value) ((ctraj_time_t)(value) / CTRAJ_REAL(10000.0))
#define CTRAJ_TIME_MS(value) ((ctraj_time_t)(value) / CTRAJ_REAL(1000.0))
#define CTRAJ_TIME_SECONDS(value) ((ctraj_time_t)(value))
#define CTRAJ_TIME_TO_SECONDS(value) ((double)(value))
#endif

#define CTRAJ_VERSION_MAJOR 0
#define CTRAJ_VERSION_MINOR 9
#define CTRAJ_VERSION_PATCH 0

typedef enum ctraj_result {
    CTRAJ_ERROR_INVALID_INPUT = -100,
    CTRAJ_ERROR_TRAJECTORY_DURATION = -101,
    CTRAJ_ERROR_UNSUPPORTED = -102,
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
    /* INT32 为 tick；FLOAT/DOUBLE 为秒。 */
    ctraj_time_t maximum_duration;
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
    /* INT32 为 tick；FLOAT/DOUBLE 为秒。 */
    ctraj_time_t minimum_duration;
} ctraj_input_t;

typedef struct ctraj_output {
    size_t degrees_of_freedom;
    ctraj_real_t new_position[CTRAJ_MAX_DOF];
    ctraj_real_t new_velocity[CTRAJ_MAX_DOF];
    ctraj_real_t new_acceleration[CTRAJ_MAX_DOF];
    ctraj_real_t new_jerk[CTRAJ_MAX_DOF];
    ctraj_time_t time;
    ctraj_time_t duration;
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
    ctraj_time_t jerk_time;
    ctraj_time_t acceleration_time;
    ctraj_time_t cruise_time;
    ctraj_time_t duration;
    ctraj_coefficient_t coefficient[6];
} ctraj_axis_profile_t;

typedef struct ctraj_generator {
    size_t degrees_of_freedom;
    ctraj_time_t delta_time;
    ctraj_time_t time;
    ctraj_time_t duration;
    unsigned long update_count;
    int planned;
    int multi_phase;
    ctraj_time_t second_phase_start;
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
                          ctraj_time_t delta_time);

ctraj_result_t ctraj_init_with_config(ctraj_generator_t* generator,
                                      size_t degrees_of_freedom,
                                      ctraj_time_t delta_time,
                                      const ctraj_config_t* config);

ctraj_result_t ctraj_validate_input(const ctraj_generator_t* generator,
                                    const ctraj_input_t* input,
                                    char* error_message,
                                    size_t error_message_capacity);

ctraj_result_t ctraj_plan(ctraj_generator_t* generator,
                          const ctraj_input_t* input);

ctraj_result_t ctraj_sample(const ctraj_generator_t* generator,
                            ctraj_time_t time,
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

ctraj_time_t ctraj_get_duration(const ctraj_generator_t* generator);
const char* ctraj_result_string(ctraj_result_t result);

#ifdef __cplusplus
}
#endif

#endif
