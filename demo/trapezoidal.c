#include <stdio.h>
#include <stdlib.h>

#include "ctrajectory/ctrajectory.h"

int main(void) {
    const size_t dofs = 2;
    ctraj_config_t config;
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result = CTRAJ_WORKING;
    size_t axis;
    unsigned long cycle = 0;

    ctraj_config_init(&config);
    config.mode = CTRAJ_MODE_EMBEDDED;
    if (ctraj_init_with_config(&generator, dofs, CTRAJ_TIME_MS(1),
                               &config) < 0) {
        fprintf(stderr, "梯形轨迹规划器初始化失败\n");
        return EXIT_FAILURE;
    }

    ctraj_input_init(&input, dofs);
    input.position_profile = CTRAJ_POSITION_PROFILE_TRAPEZOIDAL;
    input.target_position[0] = CTRAJ_REAL(1200);
    input.target_position[1] = -CTRAJ_REAL(350);

    for (axis = 0; axis < dofs; ++axis) {
        input.max_velocity[axis] = CTRAJ_REAL(800);
        input.max_acceleration[axis] = CTRAJ_REAL(1500);
        /* 梯形段不限制 jerk，但统一输入校验仍要求 max_jerk 为正。 */
        input.max_jerk[axis] = CTRAJ_REAL(5000);
    }

    puts("cycle,time,p0,v0,a0,p1,v1,a1,new_calculation");
    while (result == CTRAJ_WORKING) {
        /* 运动中修改目标，规划器会先同步停车，再执行新的梯形轨迹。 */
        if (cycle == 400UL) {
            input.target_position[0] = -CTRAJ_REAL(400);
            input.target_position[1] = CTRAJ_REAL(200);
        }

        result = ctraj_update_online(&generator, &input, &output);
        if (result < 0) {
            char message[128];
            (void)ctraj_validate_input(&generator, &input,
                                       message, sizeof(message));
            fprintf(stderr, "梯形轨迹规划失败: %s (%s)\n",
                    ctraj_result_string(result), message);
            return EXIT_FAILURE;
        }

        if (cycle % 50UL == 0UL || output.new_calculation
            || result == CTRAJ_FINISHED) {
            printf("%lu,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d\n",
                   cycle,
                   CTRAJ_TIME_TO_SECONDS(output.time),
                   CTRAJ_TO_DOUBLE(output.new_position[0]),
                   CTRAJ_TO_DOUBLE(output.new_velocity[0]),
                   CTRAJ_TO_DOUBLE(output.new_acceleration[0]),
                   CTRAJ_TO_DOUBLE(output.new_position[1]),
                   CTRAJ_TO_DOUBLE(output.new_velocity[1]),
                   CTRAJ_TO_DOUBLE(output.new_acceleration[1]),
                   output.new_calculation);
        }
        ctraj_pass_output_to_input(&output, &input);
        ++cycle;
    }

    return EXIT_SUCCESS;
}
