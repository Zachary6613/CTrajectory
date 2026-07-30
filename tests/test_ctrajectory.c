#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "ctrajectory/ctrajectory.h"

#define CHECK(condition, message) \
    do { \
        if (!(condition)) { \
            fprintf(stderr, "FAIL: %s (line %d)\n", message, __LINE__); \
            return 0; \
        } \
    } while (0)

static int within_numeric_limit(ctraj_real_t value, ctraj_real_t limit) {
#if CTRAJ_REAL_IS_FLOAT
    const ctraj_real_t tolerance =
        CTRAJ_REAL(8.0) * CTRAJ_REAL(FLT_EPSILON)
        * fmaxf(CTRAJ_REAL(1.0), fabsf(limit));
    return fabsf(value) <= fabsf(limit) + tolerance;
#else
    const ctraj_real_t tolerance =
        CTRAJ_REAL(32.0) * CTRAJ_REAL(DBL_EPSILON)
        * fmax(CTRAJ_REAL(1.0), fabs(limit));
    return fabs(value) <= fabs(limit) + tolerance;
#endif
}

static int test_rest_to_rest_scurve(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result;
    const ctraj_real_t targets[4] = {CTRAJ_REAL(1.0), -CTRAJ_TIME_MS(250), CTRAJ_REAL(0.0), CTRAJ_REAL(2.0)};
    const ctraj_real_t max_velocity[4] = {CTRAJ_REAL(0.8), CTRAJ_REAL(0.4), CTRAJ_REAL(1.0), CTRAJ_REAL(1.2)};
    const ctraj_real_t max_acceleration[4] = {CTRAJ_REAL(1.5), CTRAJ_REAL(0.9), CTRAJ_REAL(2.0), CTRAJ_REAL(1.0)};
    const ctraj_real_t max_jerk[4] = {CTRAJ_REAL(5.0), CTRAJ_REAL(3.0), CTRAJ_REAL(8.0), CTRAJ_REAL(2.5)};
    size_t axis;
    unsigned long guard = 0;

    CHECK(ctraj_init(&generator, 4, CTRAJ_TIME_MS(0.5)) == CTRAJ_FINISHED,
          "初始化失败");
    ctraj_input_init(&input, 4);
    for (axis = 0; axis < 4; ++axis) {
        input.target_position[axis] = targets[axis];
        input.max_velocity[axis] = max_velocity[axis];
        input.max_acceleration[axis] = max_acceleration[axis];
        input.max_jerk[axis] = max_jerk[axis];
    }

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING, "七段轨迹规划失败");
    do {
        result = ctraj_update(&generator, &output);
        CHECK(result >= 0, "七段轨迹更新失败");
        for (axis = 0; axis < 4; ++axis) {
            CHECK(within_numeric_limit(output.new_velocity[axis], max_velocity[axis]),
                  "七段轨迹速度越限");
            CHECK(within_numeric_limit(output.new_acceleration[axis], max_acceleration[axis]),
                  "七段轨迹加速度越限");
            CHECK(within_numeric_limit(output.new_jerk[axis], max_jerk[axis]),
                  "七段轨迹 jerk 越限");
        }
        CHECK(++guard < 1000000UL, "七段轨迹未正常结束");
    } while (result == CTRAJ_WORKING);

    for (axis = 0; axis < 4; ++axis) {
        CHECK(fabs(output.new_position[axis] - targets[axis]) < CTRAJ_REAL(1e-9),
              "七段轨迹终点位置不正确");
        CHECK(fabs(output.new_velocity[axis]) < CTRAJ_REAL(1e-12), "终点速度不为零");
        CHECK(fabs(output.new_acceleration[axis]) < CTRAJ_REAL(1e-12), "终点加速度不为零");
    }
    return 1;
}

static int test_arbitrary_boundary_state(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result;
    unsigned long guard = 0;

    CHECK(ctraj_init(&generator, 1, CTRAJ_TIME_MS(0.5)) == CTRAJ_FINISHED,
          "运动边界规划器初始化失败");
    ctraj_input_init(&input, 1);
    input.current_position[0] = -CTRAJ_REAL(0.2);
    input.current_velocity[0] = CTRAJ_REAL(0.2);
    input.current_acceleration[0] = CTRAJ_REAL(0.1);
    input.target_position[0] = CTRAJ_REAL(1.2);
    input.target_velocity[0] = -CTRAJ_REAL(0.1);
    input.target_acceleration[0] = -CTRAJ_REAL(0.05);
    input.max_velocity[0] = CTRAJ_REAL(1.0);
    input.max_acceleration[0] = CTRAJ_REAL(1.5);
    input.max_jerk[0] = CTRAJ_REAL(4.0);
    input.minimum_duration = CTRAJ_TIME_SECONDS(2);

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING,
          "任意初末状态规划失败");
    CHECK(ctraj_get_duration(&generator) >= CTRAJ_TIME_SECONDS(2), "未满足最短持续时间");

    do {
        result = ctraj_update(&generator, &output);
        CHECK(result >= 0, "运动边界轨迹更新失败");
        CHECK(within_numeric_limit(output.new_velocity[0], input.max_velocity[0]),
              "运动边界轨迹速度越限");
        CHECK(within_numeric_limit(output.new_acceleration[0], input.max_acceleration[0]),
              "运动边界轨迹加速度越限");
        CHECK(within_numeric_limit(output.new_jerk[0], input.max_jerk[0]),
              "运动边界轨迹 jerk 越限");
        CHECK(++guard < 1000000UL, "运动边界轨迹未正常结束");
    } while (result == CTRAJ_WORKING);

    CHECK(fabs(output.new_position[0] - input.target_position[0]) < CTRAJ_REAL(1e-9),
          "运动边界终点位置错误");
    CHECK(fabs(output.new_velocity[0] - input.target_velocity[0]) < CTRAJ_REAL(1e-9),
          "运动边界终点速度错误");
    CHECK(fabs(output.new_acceleration[0] - input.target_acceleration[0]) < CTRAJ_REAL(1e-9),
          "运动边界终点加速度错误");
    return 1;
}

static int test_online_replanning(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result = CTRAJ_WORKING;
    ctraj_real_t position_before_replan = CTRAJ_REAL(0.0);
    ctraj_real_t velocity_before_replan = CTRAJ_REAL(0.0);
    ctraj_real_t acceleration_before_replan = CTRAJ_REAL(0.0);
    unsigned long cycle = 0;

    CHECK(ctraj_init(&generator, 1, CTRAJ_TIME_MS(1)) == CTRAJ_FINISHED,
          "在线规划器初始化失败");
    ctraj_input_init(&input, 1);
    input.target_position[0] = CTRAJ_REAL(1.0);
    input.max_velocity[0] = CTRAJ_REAL(0.8);
    input.max_acceleration[0] = CTRAJ_REAL(1.5);
    input.max_jerk[0] = CTRAJ_REAL(5.0);

    while (result == CTRAJ_WORKING) {
        if (cycle == 200) {
            position_before_replan = input.current_position[0];
            velocity_before_replan = input.current_velocity[0];
            acceleration_before_replan = input.current_acceleration[0];
            input.target_position[0] = -CTRAJ_REAL(0.4);
        }

        result = ctraj_update_online(&generator, &input, &output);
        CHECK(result >= 0, "在线重新规划失败");
        if (cycle == 0 || cycle == 200) {
            CHECK(output.new_calculation == 1, "输入变化后没有触发新规划");
        } else {
            CHECK(output.new_calculation == 0, "输入未变化却重复规划");
        }
        if (cycle == 200) {
            CHECK(fabs(output.new_position[0] - position_before_replan) < CTRAJ_REAL(0.002),
                  "在线改目标导致位置跳变");
            CHECK(fabs(output.new_velocity[0] - velocity_before_replan) < CTRAJ_REAL(0.01),
                  "在线改目标导致速度跳变");
            CHECK(fabs(output.new_acceleration[0] - acceleration_before_replan) < CTRAJ_REAL(0.01),
                  "在线改目标导致加速度跳变");
        }
        CHECK(within_numeric_limit(output.new_velocity[0], input.max_velocity[0]),
              "在线轨迹速度越限");
        CHECK(within_numeric_limit(output.new_acceleration[0], input.max_acceleration[0]),
              "在线轨迹加速度越限");
        CHECK(within_numeric_limit(output.new_jerk[0], input.max_jerk[0]),
              "在线轨迹 jerk 越限");
        ctraj_pass_output_to_input(&output, &input);
        CHECK(++cycle < 1000000UL, "在线轨迹未正常结束");
    }

    CHECK(fabs(output.new_position[0] + CTRAJ_REAL(0.4)) < CTRAJ_REAL(1e-9), "在线轨迹终点错误");
    return 1;
}

static int test_disabled_axis(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_time_t duration;

    CHECK(ctraj_init(&generator, 2, CTRAJ_TIME_MS(1)) == CTRAJ_FINISHED,
          "禁用轴规划器初始化失败");
    ctraj_input_init(&input, 2);
    input.target_position[0] = CTRAJ_REAL(1.0);
    input.max_velocity[0] = CTRAJ_REAL(1.0);
    input.max_acceleration[0] = CTRAJ_REAL(2.0);
    input.max_jerk[0] = CTRAJ_REAL(5.0);
    input.enabled[1] = 0;
    input.current_position[1] = CTRAJ_REAL(2.0);
    input.current_velocity[1] = CTRAJ_REAL(0.2);
    input.current_acceleration[1] = CTRAJ_REAL(0.1);

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING, "含禁用轴规划失败");
    duration = ctraj_get_duration(&generator);
    CHECK(ctraj_sample(&generator, duration, &output) == CTRAJ_FINISHED,
          "禁用轴终点采样失败");
    CHECK(fabs(output.new_position[1]
               - (CTRAJ_REAL(2.0) + CTRAJ_REAL(0.2) * duration + CTRAJ_REAL(0.05) * duration * duration)) < CTRAJ_REAL(1e-9),
          "禁用轴没有保持恒加速度运动");
    CHECK(fabs(output.new_velocity[1] - (CTRAJ_REAL(0.2) + CTRAJ_REAL(0.1) * duration)) < CTRAJ_REAL(1e-9),
          "禁用轴速度错误");
    return 1;
}

static int test_embedded_mode(void) {
    ctraj_config_t config;
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result;
    unsigned long guard = 0;

    ctraj_config_init(&config);
    config.mode = CTRAJ_MODE_EMBEDDED;
    config.maximum_duration = CTRAJ_TIME_SECONDS(30);
    CHECK(ctraj_init_with_config(&generator, 2, CTRAJ_TIME_MS(1), &config)
              == CTRAJ_FINISHED,
          "单片机模式初始化失败");
    CHECK(generator.config.mode == CTRAJ_MODE_EMBEDDED,
          "单片机模式配置未保存");

    ctraj_input_init(&input, 2);
    input.current_velocity[0] = CTRAJ_REAL(0.15);
    input.current_acceleration[0] = CTRAJ_REAL(0.05);
    input.target_position[0] = CTRAJ_REAL(0.8);
    input.target_velocity[0] = -CTRAJ_REAL(0.1);
    input.target_position[1] = -CTRAJ_REAL(0.4);
    input.max_velocity[0] = CTRAJ_REAL(0.8);
    input.max_velocity[1] = CTRAJ_REAL(0.6);
    input.max_acceleration[0] = CTRAJ_REAL(1.2);
    input.max_acceleration[1] = CTRAJ_REAL(1.0);
    input.max_jerk[0] = CTRAJ_REAL(4.0);
    input.max_jerk[1] = CTRAJ_REAL(3.0);

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING,
          "单片机模式任意状态规划失败");
    do {
        result = ctraj_update(&generator, &output);
        CHECK(result >= 0, "单片机模式更新失败");
        CHECK(within_numeric_limit(output.new_velocity[0], input.max_velocity[0]),
              "单片机模式速度越限");
        CHECK(within_numeric_limit(output.new_acceleration[0], input.max_acceleration[0]),
              "单片机模式加速度越限");
        CHECK(within_numeric_limit(output.new_jerk[0], input.max_jerk[0]),
              "单片机模式 jerk 越限");
        CHECK(++guard < 100000UL, "单片机模式轨迹未结束");
    } while (result == CTRAJ_WORKING);

    CHECK(fabs(output.new_position[0] - CTRAJ_REAL(0.8)) < CTRAJ_REAL(1e-9),
          "单片机模式第一轴终点错误");
    CHECK(fabs(output.new_position[1] + CTRAJ_REAL(0.4)) < CTRAJ_REAL(1e-9),
          "单片机模式第二轴终点错误");

    config.constraint_samples = 4U;
    CHECK(ctraj_init_with_config(&generator, 1, CTRAJ_TIME_MS(1), &config)
              == CTRAJ_ERROR_INVALID_INPUT,
          "没有拒绝过低的约束采样数");
    return 1;
}

static int test_velocity_control(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result;
    unsigned long guard = 0;
    size_t axis;

    CHECK(ctraj_init(&generator, 2, CTRAJ_TIME_MS(0.5)) == CTRAJ_FINISHED,
          "速度控制规划器初始化失败");
    ctraj_input_init(&input, 2);
    input.control_interface = CTRAJ_CONTROL_VELOCITY;
    input.current_position[0] = CTRAJ_REAL(2.0);
    input.current_position[1] = -CTRAJ_REAL(1.0);
    input.current_velocity[0] = CTRAJ_REAL(0.4);
    input.current_velocity[1] = -CTRAJ_REAL(0.2);
    input.current_acceleration[0] = CTRAJ_REAL(0.1);
    input.target_velocity[0] = -CTRAJ_REAL(0.5);
    input.target_velocity[1] = CTRAJ_REAL(0.7);
    input.target_acceleration[1] = CTRAJ_REAL(0.1);
    input.target_position[0] = CTRAJ_REAL(1000.0); /* 速度模式应忽略目标位置。 */
    input.target_position[1] = -CTRAJ_REAL(1000.0);

    for (axis = 0; axis < 2; ++axis) {
        input.max_velocity[axis] = CTRAJ_REAL(0.0); /* 速度模式应忽略速度上限。 */
        input.max_acceleration[axis] = axis == 0 ? CTRAJ_REAL(1.2) : CTRAJ_REAL(1.0);
        input.max_jerk[axis] = axis == 0 ? CTRAJ_REAL(4.0) : CTRAJ_REAL(3.0);
    }

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING,
          "速度控制轨迹规划失败");
    do {
        result = ctraj_update(&generator, &output);
        CHECK(result >= 0, "速度控制轨迹更新失败");
        for (axis = 0; axis < 2; ++axis) {
            CHECK(within_numeric_limit(output.new_acceleration[axis],
                                       input.max_acceleration[axis]),
                  "速度控制加速度越限");
            CHECK(within_numeric_limit(output.new_jerk[axis], input.max_jerk[axis]),
                  "速度控制 jerk 越限");
            CHECK(isfinite(output.new_position[axis]), "速度积分位置无效");
        }
        CHECK(++guard < 100000UL, "速度控制轨迹未结束");
    } while (result == CTRAJ_WORKING);

    CHECK(fabs(output.new_velocity[0] + CTRAJ_REAL(0.5)) < CTRAJ_REAL(1e-9),
          "速度控制第一轴目标速度错误");
    CHECK(fabs(output.new_velocity[1] - CTRAJ_REAL(0.7)) < CTRAJ_REAL(1e-9),
          "速度控制第二轴目标速度错误");
    CHECK(fabs(output.new_acceleration[1] - CTRAJ_REAL(0.1)) < CTRAJ_REAL(1e-9),
          "速度控制目标加速度错误");

    CHECK(ctraj_init(&generator, 1, CTRAJ_TIME_MS(1)) == CTRAJ_FINISHED,
          "在线速度控制初始化失败");
    ctraj_input_init(&input, 1);
    input.control_interface = CTRAJ_CONTROL_VELOCITY;
    input.target_velocity[0] = CTRAJ_REAL(0.5);
    input.max_acceleration[0] = CTRAJ_REAL(1.0);
    input.max_jerk[0] = CTRAJ_REAL(3.0);

    CHECK(ctraj_update_online(&generator, &input, &output) == CTRAJ_WORKING,
          "在线速度控制首次规划失败");
    CHECK(output.new_calculation == 1, "在线速度控制未报告首次规划");
    ctraj_pass_output_to_input(&output, &input);

    input.target_position[0] = CTRAJ_REAL(123.0);
    input.max_velocity[0] = CTRAJ_REAL(0.01);
    CHECK(ctraj_update_online(&generator, &input, &output) == CTRAJ_WORKING,
          "速度模式忽略参数变化后更新失败");
    CHECK(output.new_calculation == 0,
          "目标位置或速度上限错误触发了速度模式重规划");
    ctraj_pass_output_to_input(&output, &input);

    input.target_velocity[0] = -CTRAJ_TIME_MS(250);
    CHECK(ctraj_update_online(&generator, &input, &output) == CTRAJ_WORKING,
          "在线修改目标速度失败");
    CHECK(output.new_calculation == 1, "目标速度变化没有触发重新规划");
    return 1;
}

static int test_large_online_reversal_fallback(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result = CTRAJ_WORKING;
    unsigned long cycle = 0;

    CHECK(ctraj_init(&generator, 1, CTRAJ_TIME_MS(1)) == CTRAJ_FINISHED,
          "大数值在线反向规划器初始化失败");
    ctraj_input_init(&input, 1);
    input.target_position[0] = CTRAJ_REAL(327670.0);
    input.max_velocity[0] = CTRAJ_REAL(32767.0);
    input.max_acceleration[0] = CTRAJ_REAL(32767.0);
    input.max_jerk[0] = CTRAJ_REAL(32767.0);

    while (result == CTRAJ_WORKING) {
        if (cycle == 300) {
            input.target_position[0] = -CTRAJ_REAL(327670.0);
        }

        result = ctraj_update_online(&generator, &input, &output);
        CHECK(result >= 0, "大数值在线反向仍然规划失败");
        CHECK(within_numeric_limit(output.new_velocity[0], input.max_velocity[0]),
              "多阶段回退速度越限");
        CHECK(within_numeric_limit(output.new_acceleration[0], input.max_acceleration[0]),
              "多阶段回退加速度越限");
        CHECK(within_numeric_limit(output.new_jerk[0], input.max_jerk[0]),
              "多阶段回退 jerk 越限");

        if (cycle == 300) {
            CHECK(output.new_calculation == 1, "反向目标没有触发重新规划");
            CHECK(generator.multi_phase == 1, "没有启用停车后运动回退");
        }

        ctraj_pass_output_to_input(&output, &input);
        CHECK(++cycle < 50000UL, "大数值在线反向轨迹未结束");
    }

    CHECK(fabs(output.new_position[0] + CTRAJ_REAL(327670.0)) < CTRAJ_REAL(1e-8),
          "大数值在线反向终点位置错误");
    CHECK(fabs(output.new_velocity[0]) < CTRAJ_REAL(1e-10),
          "大数值在线反向终点速度不为零");
    CHECK(fabs(output.new_acceleration[0]) < CTRAJ_REAL(1e-10),
          "大数值在线反向终点加速度不为零");
    return 1;
}

static int test_linear_velocity_profile(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result;
    unsigned long guard = 0;
    size_t axis;

    CHECK(ctraj_init(&generator, 2, CTRAJ_TIME_MS(1)) == CTRAJ_FINISHED,
          "线性速度规划器初始化失败");
    ctraj_input_init(&input, 2);
    input.control_interface = CTRAJ_CONTROL_VELOCITY;
    input.velocity_profile = CTRAJ_VELOCITY_PROFILE_LINEAR;
    input.current_position[0] = CTRAJ_REAL(0.0);
    input.current_position[1] = CTRAJ_REAL(2.0);
    input.current_velocity[0] = CTRAJ_REAL(0.0);
    input.current_velocity[1] = CTRAJ_REAL(0.5);
    input.target_velocity[0] = CTRAJ_REAL(1.0);
    input.target_velocity[1] = -CTRAJ_REAL(0.5);
    input.max_acceleration[0] = CTRAJ_REAL(2.0);
    input.max_acceleration[1] = CTRAJ_REAL(1.0);
    input.max_jerk[0] = CTRAJ_REAL(0.0);
    input.max_jerk[1] = CTRAJ_REAL(0.0);

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING,
          "线性速度轨迹规划失败");
    CHECK(fabs(ctraj_get_duration(&generator) - CTRAJ_TIME_SECONDS(1))
              < CTRAJ_REAL(1e-6),
          "线性速度多轴同步时间错误");
    CHECK(ctraj_sample(&generator, CTRAJ_TIME_MS(250), &output)
              == CTRAJ_WORKING,
          "线性速度轨迹采样失败");
    CHECK(fabs(output.new_position[0] - CTRAJ_REAL(0.03125))
              < CTRAJ_REAL(1e-6),
          "线性速度轨迹积分位置错误");
    CHECK(fabs(output.new_velocity[0] - CTRAJ_TIME_MS(250))
              < CTRAJ_REAL(1e-6),
          "线性速度轨迹速度错误");
    CHECK(fabs(output.new_acceleration[0] - CTRAJ_REAL(1.0))
              < CTRAJ_REAL(1e-6),
          "线性速度轨迹同步加速度错误");

    do {
        result = ctraj_update(&generator, &output);
        CHECK(result >= 0, "线性速度轨迹更新失败");
        for (axis = 0; axis < 2; ++axis) {
            CHECK(within_numeric_limit(output.new_acceleration[axis],
                                       input.max_acceleration[axis]),
                  "线性速度轨迹加速度越限");
            CHECK(output.new_jerk[axis] == CTRAJ_REAL(0.0),
                  "线性速度轨迹 jerk 输出应为零");
        }
        CHECK(++guard < 100000UL, "线性速度轨迹未正常结束");
    } while (result == CTRAJ_WORKING);

    CHECK(fabs(output.new_velocity[0] - input.target_velocity[0])
              < CTRAJ_REAL(1e-9),
          "线性速度轨迹第一轴终点速度错误");
    CHECK(fabs(output.new_velocity[1] - input.target_velocity[1])
              < CTRAJ_REAL(1e-9),
          "线性速度轨迹第二轴终点速度错误");
    CHECK(fabs(output.new_position[0] - CTRAJ_REAL(0.5))
              < CTRAJ_REAL(1e-6),
          "线性速度轨迹第一轴终点位置错误");
    CHECK(fabs(output.new_position[1] - CTRAJ_REAL(2.0))
              < CTRAJ_REAL(1e-6),
          "线性速度轨迹第二轴终点位置错误");

    ctraj_pass_output_to_input(&output, &input);
    input.velocity_profile = CTRAJ_VELOCITY_PROFILE_POLYNOMIAL;
    input.target_velocity[0] = CTRAJ_REAL(0.5);
    input.target_velocity[1] = CTRAJ_REAL(0.0);
    input.max_jerk[0] = CTRAJ_REAL(4.0);
    input.max_jerk[1] = CTRAJ_REAL(4.0);
    CHECK(ctraj_update_online(&generator, &input, &output) == CTRAJ_WORKING,
          "在线切换速度曲线类型失败");
    CHECK(output.new_calculation == 1,
          "切换速度曲线类型没有触发重新规划");

    input.velocity_profile = (ctraj_velocity_profile_t)99;
    CHECK(ctraj_validate_input(&generator, &input, NULL, 0)
              == CTRAJ_ERROR_INVALID_INPUT,
          "没有拒绝无效的速度曲线类型");
    return 1;
}

static int test_trapezoidal_position_profile(void) {
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result;
    ctraj_real_t previous_position[2] = {CTRAJ_REAL(0.0), CTRAJ_REAL(0.0)};
    unsigned long guard = 0;
    size_t axis;

    CHECK(ctraj_init(&generator, 2, CTRAJ_TIME_MS(1)) == CTRAJ_FINISHED,
          "梯形位置规划器初始化失败");
    ctraj_input_init(&input, 2);
    input.position_profile = CTRAJ_POSITION_PROFILE_TRAPEZOIDAL;
    input.target_position[0] = CTRAJ_REAL(6.0);
    input.target_position[1] = -CTRAJ_REAL(1.0);
    for (axis = 0; axis < 2; ++axis) {
        input.max_velocity[axis] = CTRAJ_REAL(2.0);
        input.max_acceleration[axis] = CTRAJ_REAL(1.0);
        input.max_jerk[axis] = CTRAJ_REAL(4.0);
    }

    CHECK(ctraj_plan(&generator, &input) == CTRAJ_WORKING,
          "梯形位置轨迹规划失败");
    CHECK(fabs(ctraj_get_duration(&generator) - CTRAJ_TIME_SECONDS(5))
              < CTRAJ_REAL(1e-5),
          "完整梯形轨迹持续时间错误");
    CHECK(ctraj_sample(&generator, CTRAJ_TIME_SECONDS(1), &output)
              == CTRAJ_WORKING,
          "梯形位置轨迹采样失败");
    CHECK(fabs(output.new_position[0] - CTRAJ_REAL(0.5))
              < CTRAJ_REAL(1e-5),
          "梯形位置轨迹加速段位置错误");
    CHECK(fabs(output.new_velocity[0] - CTRAJ_REAL(1.0))
              < CTRAJ_REAL(1e-5),
          "梯形位置轨迹加速段速度错误");
    CHECK(fabs(output.new_acceleration[0] - CTRAJ_REAL(1.0))
              < CTRAJ_REAL(1e-5),
          "梯形位置轨迹加速段加速度错误");

    do {
        result = ctraj_update(&generator, &output);
        CHECK(result >= 0, "梯形位置轨迹更新失败");
        for (axis = 0; axis < 2; ++axis) {
            CHECK(within_numeric_limit(output.new_velocity[axis],
                                       input.max_velocity[axis]),
                  "梯形位置轨迹速度越限");
            CHECK(within_numeric_limit(output.new_acceleration[axis],
                                       input.max_acceleration[axis]),
                  "梯形位置轨迹加速度越限");
            CHECK(output.new_jerk[axis] == CTRAJ_REAL(0.0),
                  "梯形位置轨迹 jerk 输出应为零");
        }
        CHECK(output.new_position[0] + CTRAJ_REAL(1e-6)
                  >= previous_position[0],
              "梯形位置轨迹正向位置不单调");
        CHECK(output.new_position[1] - CTRAJ_REAL(1e-6)
                  <= previous_position[1],
              "梯形位置轨迹反向位置不单调");
        previous_position[0] = output.new_position[0];
        previous_position[1] = output.new_position[1];
        CHECK(++guard < 100000UL, "梯形位置轨迹未正常结束");
    } while (result == CTRAJ_WORKING);

    CHECK(fabs(output.new_position[0] - input.target_position[0])
              < CTRAJ_REAL(1e-9),
          "梯形位置轨迹第一轴终点错误");
    CHECK(fabs(output.new_position[1] - input.target_position[1])
              < CTRAJ_REAL(1e-9),
          "同步三角形轨迹第二轴终点错误");

    ctraj_pass_output_to_input(&output, &input);
    input.target_position[0] = CTRAJ_REAL(7.0);
    input.target_position[1] = -CTRAJ_REAL(1.0);
    input.position_profile = CTRAJ_POSITION_PROFILE_S_CURVE;
    CHECK(ctraj_update_online(&generator, &input, &output) == CTRAJ_WORKING,
          "在线切换位置曲线类型失败");
    CHECK(output.new_calculation == 1,
          "切换位置曲线类型没有触发重新规划");

    input.position_profile = (ctraj_position_profile_t)99;
    CHECK(ctraj_validate_input(&generator, &input, NULL, 0)
              == CTRAJ_ERROR_INVALID_INPUT,
          "没有拒绝无效的位置曲线类型");
    return 1;
}

static int test_online_trapezoidal_replanning(void) {
    ctraj_config_t config;
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result = CTRAJ_WORKING;
    ctraj_real_t position_before_replan = CTRAJ_REAL(0.0);
    ctraj_real_t velocity_before_replan = CTRAJ_REAL(0.0);
    unsigned long cycle = 0;

    ctraj_config_init(&config);
    config.mode = CTRAJ_MODE_EMBEDDED;
    config.constraint_samples = 8U;
    config.duration_search_iterations = 8U;
    CHECK(ctraj_init_with_config(&generator, 1, CTRAJ_TIME_MS(1),
                                 &config) == CTRAJ_FINISHED,
          "在线梯形规划器初始化失败");
    ctraj_input_init(&input, 1);
    input.position_profile = CTRAJ_POSITION_PROFILE_TRAPEZOIDAL;
    input.target_position[0] = CTRAJ_REAL(3.0);
    input.max_velocity[0] = CTRAJ_REAL(1.0);
    input.max_acceleration[0] = CTRAJ_REAL(2.0);
    input.max_jerk[0] = CTRAJ_REAL(5.0);

    while (result == CTRAJ_WORKING) {
        if (cycle == 150UL) {
            position_before_replan = input.current_position[0];
            velocity_before_replan = input.current_velocity[0];
            input.target_position[0] = -CTRAJ_REAL(0.5);
        }

        result = ctraj_update_online(&generator, &input, &output);
        CHECK(result >= 0, "在线梯形位置重新规划失败");
        CHECK(within_numeric_limit(output.new_velocity[0],
                                   input.max_velocity[0]),
              "在线梯形位置轨迹速度越限");
        CHECK(within_numeric_limit(output.new_acceleration[0],
                                   input.max_acceleration[0]),
              "在线梯形位置轨迹加速度越限");
        CHECK(output.new_jerk[0] == CTRAJ_REAL(0.0),
              "在线梯形位置轨迹 jerk 输出应为零");

        if (cycle == 0UL || cycle == 150UL) {
            CHECK(output.new_calculation == 1,
                  "在线梯形目标变化没有触发重新规划");
        }
        if (cycle == 150UL) {
            CHECK(generator.multi_phase == 1,
                  "在线梯形改目标没有使用停车后梯形轨迹");
            CHECK(generator.second_phase_start > CTRAJ_REAL(0.0),
                  "在线梯形停车阶段持续时间无效");
            CHECK(fabs(output.new_position[0] - position_before_replan)
                      < CTRAJ_REAL(0.002),
                  "在线梯形改目标导致位置跳变");
            CHECK(fabs(output.new_velocity[0] - velocity_before_replan)
                      < CTRAJ_REAL(0.01),
                  "在线梯形改目标导致速度跳变");
        }

        ctraj_pass_output_to_input(&output, &input);
        CHECK(++cycle < 100000UL, "在线梯形位置轨迹未正常结束");
    }

    CHECK(fabs(output.new_position[0] - input.target_position[0])
              < CTRAJ_REAL(1e-9),
          "在线梯形位置轨迹终点错误");
    CHECK(fabs(output.new_velocity[0]) < CTRAJ_REAL(1e-9),
          "在线梯形位置轨迹终点速度不为零");
    CHECK(fabs(output.new_acceleration[0]) < CTRAJ_REAL(1e-9),
          "在线梯形位置轨迹终点加速度不为零");
    return 1;
}

int main(void) {
    if (!test_rest_to_rest_scurve()
        || !test_arbitrary_boundary_state()
        || !test_online_replanning()
        || !test_disabled_axis()
        || !test_embedded_mode()
        || !test_velocity_control()
        || !test_large_online_reversal_fallback()
        || !test_linear_velocity_profile()
        || !test_trapezoidal_position_profile()
        || !test_online_trapezoidal_replanning()) {
        return EXIT_FAILURE;
    }
    puts("All CTrajectory tests passed.");
    return EXIT_SUCCESS;
}
