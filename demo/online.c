#include <stdio.h>
#include <stdlib.h>

#include "ctrajectory/ctrajectory.h"

/* 大对象放在静态存储区，避免单片机任务栈溢出。 */
static ctraj_generator_t generator;
static ctraj_input_t input;
static ctraj_output_t output;
static ctraj_output_t last_safe_output;

static void print_online_error(const ctraj_generator_t* generator,
                               const ctraj_input_t* input,
                               ctraj_result_t result) {
    if (result == CTRAJ_ERROR_INVALID_INPUT) {
        char message[128];
        (void)ctraj_validate_input(generator, input, message, sizeof(message));
        fprintf(stderr, "在线输入无效: %s\n", message);
    } else if (result == CTRAJ_ERROR_TRAJECTORY_DURATION) {
        fprintf(stderr,
                "在线重新规划失败：当前状态可能不可行，或 maximum_duration 太小\n");
    } else {
        fprintf(stderr, "在线规划失败: %s\n", ctraj_result_string(result));
    }
}

int main(void) {
    ctraj_config_t config;
    ctraj_result_t result = CTRAJ_WORKING;
    int has_safe_output = 0;
    unsigned long cycle = 0;

    ctraj_config_init(&config);
    config.mode = CTRAJ_MODE_EMBEDDED;
    if (ctraj_init_with_config(&generator, 1, CTRAJ_TIME_MS(1), &config) < 0) {
        return EXIT_FAILURE;
    }
    ctraj_input_init(&input, 1);
    input.target_position[0] = CTRAJ_REAL(1000);
    input.max_velocity[0] = CTRAJ_REAL(800);
    input.max_acceleration[0] = CTRAJ_REAL(1500);
    input.max_jerk[0] = CTRAJ_REAL(5000);

    /*
     * 注意：速度已经到达 max_velocity 时，如果加速度仍指向速度增大的方向，
     * 受 jerk 限制后速度必然会先越限，这种当前状态可能无法规划。
     */

    puts("time,position,velocity,acceleration,new_calculation");
    while (result == CTRAJ_WORKING) {
        /* 运动到 0.3 s 时，把目标从 1.0 在线修改为 -0.4。 */
        if (cycle == 300) {
            input.target_position[0] = -CTRAJ_REAL(400);
        }

        result = ctraj_update_online(&generator, &input, &output);
        if (result < 0) {
            print_online_error(&generator, &input, result);
            /*
             * 失败时 output 不保证包含本周期的新指令，禁止继续直接使用它。
             * 真实控制器应保持 last_safe_output，或切换到独立的安全减速/急停逻辑。
             */
            if (has_safe_output) {
                fprintf(stderr,
                        "保持上一条安全指令: position=%.6f, velocity=%.6f\n",
                        CTRAJ_TO_DOUBLE(last_safe_output.new_position[0]),
                        CTRAJ_TO_DOUBLE(last_safe_output.new_velocity[0]));
            }
            return EXIT_FAILURE;
        }
        last_safe_output = output;
        has_safe_output = 1;
        if (cycle % 100 == 0 || output.new_calculation
            || result == CTRAJ_FINISHED) {
            printf("%.6f,%.6f,%.6f,%.6f,%d\n",
                   CTRAJ_TIME_TO_SECONDS(output.time),
                   CTRAJ_TO_DOUBLE(output.new_position[0]),
                   CTRAJ_TO_DOUBLE(output.new_velocity[0]),
                   CTRAJ_TO_DOUBLE(output.new_acceleration[0]),
                   output.new_calculation);
        }

        /* 和 Ruckig 的 pass_to_input 用法相同：回填下一周期当前状态。 */
        ctraj_pass_output_to_input(&output, &input);
        ++cycle;
    }
    return EXIT_SUCCESS;
}
