#include <stdio.h>
#include <stdlib.h>

#include "ctrajectory/ctrajectory.h"

static void print_planning_error(const ctraj_generator_t* generator,
                                 const ctraj_input_t* input,
                                 ctraj_result_t result) {
    if (result == CTRAJ_ERROR_INVALID_INPUT) {
        char message[128];
        (void)ctraj_validate_input(generator, input, message, sizeof(message));
        fprintf(stderr, "输入参数无效: %s\n", message);
    } else if (result == CTRAJ_ERROR_TRAJECTORY_DURATION) {
        fprintf(stderr,
                "没有找到可行轨迹：请检查当前运动状态、运动限制和 maximum_duration\n");
    } else {
        fprintf(stderr, "轨迹规划失败: %s\n", ctraj_result_string(result));
    }
}

int main(void) {
    const size_t dofs = 3;
    const ctraj_time_t cycle_time = CTRAJ_TIME_MS(1);
    ctraj_generator_t generator;
    ctraj_input_t input;
    ctraj_output_t output;
    ctraj_result_t result;
    size_t axis;
    unsigned long cycle = 0;

    if (ctraj_init(&generator, dofs, cycle_time) < 0) {
        fprintf(stderr, "规划器初始化失败\n");
        return EXIT_FAILURE;
    }

    ctraj_input_init(&input, dofs);
    input.target_position[0] = CTRAJ_REAL(1000);
    input.target_position[1] = -CTRAJ_REAL(600);
    input.target_position[2] = CTRAJ_REAL(250);

    for (axis = 0; axis < dofs; ++axis) {
        input.max_velocity[axis] = CTRAJ_REAL(800);
        input.max_acceleration[axis] = CTRAJ_REAL(1500);
        input.max_jerk[axis] = CTRAJ_REAL(5000);
    }

    /*
     * 静止到静止且限制为正时通常都能成功。非零初末速度/加速度时，
     * 当前五次多项式算法可能找不到可行轨迹，因此必须检查返回值。
     */
    result = ctraj_plan(&generator, &input);
    if (result < 0) {
        print_planning_error(&generator, &input, result);
        return EXIT_FAILURE;
    }

    printf("同步轨迹总时长: %.6f s\n",
           CTRAJ_TIME_TO_SECONDS(ctraj_get_duration(&generator)));
    printf("time,p0,v0,a0,p1,v1,a1,p2,v2,a2\n");

    do {
        result = ctraj_update(&generator, &output);
        if (result < 0) {
            fprintf(stderr, "轨迹更新失败: %s\n", ctraj_result_string(result));
            return EXIT_FAILURE;
        }

        if (cycle % 100 == 0 || result == CTRAJ_FINISHED) {
            printf("%.6f", CTRAJ_TIME_TO_SECONDS(output.time));
            for (axis = 0; axis < dofs; ++axis) {
                printf(",%.6f,%.6f,%.6f",
                       CTRAJ_TO_DOUBLE(output.new_position[axis]),
                       CTRAJ_TO_DOUBLE(output.new_velocity[axis]),
                       CTRAJ_TO_DOUBLE(output.new_acceleration[axis]));
            }
            putchar('\n');
        }
        ++cycle;
    } while (result == CTRAJ_WORKING);

    return EXIT_SUCCESS;
}
