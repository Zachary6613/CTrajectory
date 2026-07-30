#include "ctrajectory/ctrajectory.h"

typedef enum ctraj_internal_profile_type {
    CTRAJ_PROFILE_SCURVE = 1,
    CTRAJ_PROFILE_POLYNOMIAL = 2,
    CTRAJ_PROFILE_CONSTANT_ACCELERATION = 3,
    CTRAJ_PROFILE_VELOCITY = 4,
    CTRAJ_PROFILE_TRAPEZOIDAL = 5,
    CTRAJ_PROFILE_LINEAR_VELOCITY = 6
} ctraj_internal_profile_type_t;

#if CTRAJ_REAL_IS_FIXED
#include <limits.h>
#include <string.h>

#define TICKS_PER_SECOND ((uint64_t)CTRAJ_TICKS_PER_SECOND)
#define STATE_SCALE INT64_C(10000)
#define NORMALIZED_SCALE INT64_C(1000000)

static int32_t clamp_i32(int64_t value) {
    if (value > INT32_MAX) return INT32_MAX;
    if (value < INT32_MIN) return INT32_MIN;
    return (int32_t)value;
}

static int32_t abs_i32(int32_t value) {
    return value == INT32_MIN ? INT32_MAX : (value < 0 ? -value : value);
}

static uint64_t abs_difference_i32(int32_t a, int32_t b) {
    int64_t difference = (int64_t)a - b;
    return (uint64_t)(difference < 0 ? -difference : difference);
}

static ctraj_time_t max_time(ctraj_time_t a, ctraj_time_t b) {
    return a > b ? a : b;
}

static ctraj_time_t min_time(ctraj_time_t a, ctraj_time_t b) {
    return a < b ? a : b;
}

static uint64_t ceil_div_u64(uint64_t numerator, uint64_t denominator) {
    if (denominator == 0) return UINT64_MAX;
    return numerator / denominator + (numerator % denominator != 0);
}

static uint64_t isqrt_u64(uint64_t value) {
    uint64_t result = 0;
    uint64_t bit = UINT64_C(1) << 62;
    while (bit > value) bit >>= 2;
    while (bit != 0) {
        if (value >= result + bit) {
            value -= result + bit;
            result = (result >> 1) + bit;
        } else {
            result >>= 1;
        }
        bit >>= 2;
    }
    return result;
}

static uint64_t icbrt_u64(uint64_t value) {
    uint64_t low = 0;
    uint64_t high = UINT32_MAX;
    while (low + 1 < high) {
        uint64_t middle = low + (high - low) / 2;
        uint64_t square;
        if (middle != 0 && middle > value / middle) {
            high = middle;
            continue;
        }
        square = middle * middle;
        if (middle != 0 && square > value / middle) high = middle;
        else if (square * middle <= value) low = middle;
        else high = middle;
    }
    return low;
}

static int64_t mul_div_i64(int64_t value, int64_t multiplier,
                           int64_t divisor) {
    if (divisor == 0) return value >= 0 ? INT64_MAX : INT64_MIN;
    return value * multiplier / divisor;
}

static int32_t scaled_to_i32(int64_t value) {
    if (value >= 0) value += STATE_SCALE / 2;
    else value -= STATE_SCALE / 2;
    return clamp_i32(value / STATE_SCALE);
}

static void set_error(char* message, size_t capacity, const char* text) {
    size_t index = 0;
    if (message == NULL || capacity == 0) return;
    while (index + 1 < capacity && text[index] != '\0') {
        message[index] = text[index];
        ++index;
    }
    message[index] = '\0';
}

static void fill_boundary(ctraj_axis_profile_t* profile,
                          const ctraj_input_t* input,
                          size_t axis) {
    memset(profile, 0, sizeof(*profile));
    profile->start = input->current_position[axis];
    profile->target = input->target_position[axis];
    profile->start_velocity = input->current_velocity[axis];
    profile->start_acceleration = input->current_acceleration[axis];
    profile->target_velocity = input->target_velocity[axis];
    profile->target_acceleration = input->target_acceleration[axis];
    profile->direction = profile->target < profile->start ? -1 : 1;
}

static int profile_at_rest(const ctraj_axis_profile_t* profile) {
    return profile->start_velocity == 0
        && profile->start_acceleration == 0
        && profile->target_velocity == 0
        && profile->target_acceleration == 0;
}

static ctraj_time_t clamp_time_u64(uint64_t value) {
    return value > UINT32_MAX ? UINT32_MAX : (ctraj_time_t)value;
}

static void calculate_scurve(ctraj_axis_profile_t* profile,
                             uint64_t distance,
                             int32_t max_velocity,
                             int32_t max_acceleration,
                             int32_t max_jerk) {
    uint64_t tj_acceleration;
    uint64_t velocity_at_acceleration;
    uint64_t tj_velocity;
    uint64_t ta_velocity;
    uint64_t distance_to_velocity;

    profile->type = CTRAJ_PROFILE_SCURVE;
    profile->jerk = max_jerk;
    if (distance == 0) return;

    tj_acceleration = ceil_div_u64((uint64_t)max_acceleration
                                   * TICKS_PER_SECOND,
                                   (uint64_t)max_jerk);
    velocity_at_acceleration =
        (uint64_t)max_acceleration * tj_acceleration / TICKS_PER_SECOND;

    if ((uint64_t)max_velocity >= velocity_at_acceleration) {
        tj_velocity = tj_acceleration;
        ta_velocity = ceil_div_u64((uint64_t)max_velocity
                                   * TICKS_PER_SECOND,
                                   (uint64_t)max_acceleration);
        ta_velocity = ta_velocity > tj_velocity
            ? ta_velocity - tj_velocity : 0;
    } else {
        tj_velocity = isqrt_u64((uint64_t)max_velocity
                                * TICKS_PER_SECOND * TICKS_PER_SECOND
                                / (uint64_t)max_jerk);
        ta_velocity = 0;
    }

    distance_to_velocity =
        (uint64_t)max_velocity * (2 * tj_velocity + ta_velocity)
        / TICKS_PER_SECOND;

    if (distance >= distance_to_velocity) {
        profile->jerk_time = clamp_time_u64(tj_velocity);
        profile->acceleration_time = clamp_time_u64(ta_velocity);
        profile->cruise_time = clamp_time_u64(
            ceil_div_u64((distance - distance_to_velocity)
                         * TICKS_PER_SECOND,
                         (uint64_t)max_velocity));
    } else {
        uint64_t distance_to_acceleration =
            2 * (uint64_t)max_acceleration * tj_acceleration
            * tj_acceleration
            / (TICKS_PER_SECOND * TICKS_PER_SECOND);
        if (distance < distance_to_acceleration) {
            uint64_t cube = distance * TICKS_PER_SECOND
                          * TICKS_PER_SECOND * TICKS_PER_SECOND
                          / (2 * (uint64_t)max_jerk);
            profile->jerk_time = clamp_time_u64(icbrt_u64(cube));
            if (profile->jerk_time == 0) profile->jerk_time = 1;
        } else {
            uint64_t radical = tj_acceleration * tj_acceleration
                + 4 * distance * TICKS_PER_SECOND * TICKS_PER_SECOND
                  / (uint64_t)max_acceleration;
            uint64_t root = isqrt_u64(radical);
            profile->jerk_time = clamp_time_u64(tj_acceleration);
            profile->acceleration_time = root > 3 * tj_acceleration
                ? clamp_time_u64((root - 3 * tj_acceleration) / 2) : 0;
        }
    }

    profile->duration = clamp_time_u64(
        4 * (uint64_t)profile->jerk_time
        + 2 * (uint64_t)profile->acceleration_time
        + profile->cruise_time);
}

static void synchronize_scurve(ctraj_axis_profile_t* profile,
                               ctraj_time_t duration) {
    uint64_t old_duration;
    uint64_t jerk_time;
    uint64_t acceleration_time;
    int64_t jerk;
    if (profile->duration == 0 || duration <= profile->duration) return;
    old_duration = profile->duration;
    jerk_time = (uint64_t)profile->jerk_time * duration / old_duration;
    acceleration_time =
        (uint64_t)profile->acceleration_time * duration / old_duration;
    if (4 * jerk_time + 2 * acceleration_time > duration) {
        while (4 * jerk_time + 2 * acceleration_time > duration
               && acceleration_time > 0) --acceleration_time;
        while (4 * jerk_time + 2 * acceleration_time > duration
               && jerk_time > 0) --jerk_time;
    }
    profile->jerk_time = (ctraj_time_t)jerk_time;
    profile->acceleration_time = (ctraj_time_t)acceleration_time;
    profile->cruise_time = duration
        - 4 * profile->jerk_time - 2 * profile->acceleration_time;

    jerk = profile->jerk;
    jerk = mul_div_i64(jerk, (int64_t)old_duration, duration);
    jerk = mul_div_i64(jerk, (int64_t)old_duration, duration);
    jerk = mul_div_i64(jerk, (int64_t)old_duration, duration);
    if (jerk == 0 && profile->jerk != 0) jerk = 1;
    profile->jerk = clamp_i32(jerk);
    profile->duration = duration;
}

static void calculate_trapezoidal(ctraj_axis_profile_t* profile,
                                  uint64_t distance,
                                  int32_t max_velocity,
                                  int32_t max_acceleration) {
    uint64_t acceleration_time =
        ceil_div_u64((uint64_t)max_velocity * TICKS_PER_SECOND,
                     (uint64_t)max_acceleration);
    uint64_t acceleration_distance =
        (uint64_t)max_acceleration * acceleration_time * acceleration_time
        / (TICKS_PER_SECOND * TICKS_PER_SECOND);

    profile->type = CTRAJ_PROFILE_TRAPEZOIDAL;
    profile->acceleration = max_acceleration;
    if (distance == 0) return;

    if (distance >= acceleration_distance) {
        profile->acceleration_time = clamp_time_u64(acceleration_time);
        profile->cruise_time = clamp_time_u64(
            ceil_div_u64((distance - acceleration_distance)
                         * TICKS_PER_SECOND,
                         (uint64_t)max_velocity));
    } else {
        uint64_t value = distance * TICKS_PER_SECOND
                       * TICKS_PER_SECOND
                       / (uint64_t)max_acceleration;
        profile->acceleration_time = clamp_time_u64(isqrt_u64(value));
        if (profile->acceleration_time == 0)
            profile->acceleration_time = 1;
    }
    profile->duration = clamp_time_u64(
        2 * (uint64_t)profile->acceleration_time
        + profile->cruise_time);
}

static void synchronize_trapezoidal(ctraj_axis_profile_t* profile,
                                    ctraj_time_t duration) {
    uint64_t old_duration;
    uint64_t acceleration_time;
    int64_t acceleration;
    if (profile->duration == 0 || duration <= profile->duration) return;
    old_duration = profile->duration;
    acceleration_time =
        (uint64_t)profile->acceleration_time * duration / old_duration;
    if (2 * acceleration_time > duration) acceleration_time = duration / 2;
    profile->acceleration_time = (ctraj_time_t)acceleration_time;
    profile->cruise_time = duration - 2 * profile->acceleration_time;
    acceleration = profile->acceleration;
    acceleration = mul_div_i64(acceleration, (int64_t)old_duration, duration);
    acceleration = mul_div_i64(acceleration, (int64_t)old_duration, duration);
    if (acceleration == 0 && profile->acceleration != 0) acceleration = 1;
    profile->acceleration = clamp_i32(acceleration);
    profile->duration = duration;
}

static void integrate_state(int32_t jerk, ctraj_time_t dt,
                            int64_t* position, int64_t* velocity,
                            int64_t* acceleration) {
    int64_t acceleration_velocity =
        mul_div_i64(*acceleration, dt, TICKS_PER_SECOND);
    int64_t jerk_acceleration =
        mul_div_i64((int64_t)jerk * STATE_SCALE,
                    dt, TICKS_PER_SECOND);
    int64_t acceleration_position =
        mul_div_i64(acceleration_velocity, dt, TICKS_PER_SECOND) / 2;
    int64_t jerk_velocity =
        mul_div_i64(jerk_acceleration, dt, TICKS_PER_SECOND) / 2;
    int64_t jerk_position =
        mul_div_i64(mul_div_i64(jerk_acceleration, dt,
                                TICKS_PER_SECOND),
                    dt, TICKS_PER_SECOND) / 6;

    *position += mul_div_i64(*velocity, dt, TICKS_PER_SECOND)
               + acceleration_position + jerk_position;
    *velocity += acceleration_velocity + jerk_velocity;
    *acceleration += jerk_acceleration;
}

static void sample_scurve(const ctraj_axis_profile_t* profile,
                          ctraj_time_t time,
                          int32_t* position, int32_t* velocity,
                          int32_t* acceleration, int32_t* jerk) {
    const ctraj_time_t durations[7] = {
        profile->jerk_time, profile->acceleration_time,
        profile->jerk_time, profile->cruise_time,
        profile->jerk_time, profile->acceleration_time,
        profile->jerk_time
    };
    static const int signs[7] = {1, 0, -1, 0, -1, 0, 1};
    int64_t p = (int64_t)profile->start * STATE_SCALE;
    int64_t v = 0;
    int64_t a = 0;
    ctraj_time_t remaining = time;
    size_t segment;

    *jerk = 0;
    for (segment = 0; segment < 7 && remaining > 0; ++segment) {
        ctraj_time_t dt = min_time(remaining, durations[segment]);
        int32_t segment_jerk = clamp_i32(
            (int64_t)profile->direction * signs[segment] * profile->jerk);
        if (dt > 0) integrate_state(segment_jerk, dt, &p, &v, &a);
        remaining -= dt;
        *jerk = segment_jerk;
    }
    *position = scaled_to_i32(p);
    *velocity = scaled_to_i32(v);
    *acceleration = scaled_to_i32(a);
}

static void sample_trapezoidal(const ctraj_axis_profile_t* profile,
                               ctraj_time_t time,
                               int32_t* position, int32_t* velocity,
                               int32_t* acceleration, int32_t* jerk) {
    int64_t p = (int64_t)profile->start * STATE_SCALE;
    int64_t v = 0;
    int64_t a = (int64_t)profile->direction
              * profile->acceleration * STATE_SCALE;
    ctraj_time_t dt = min_time(time, profile->acceleration_time);
    integrate_state(0, dt, &p, &v, &a);
    time -= dt;
    if (time > 0) {
        a = 0;
        dt = min_time(time, profile->cruise_time);
        integrate_state(0, dt, &p, &v, &a);
        time -= dt;
    }
    if (time > 0) {
        a = -(int64_t)profile->direction
          * profile->acceleration * STATE_SCALE;
        dt = min_time(time, profile->acceleration_time);
        integrate_state(0, dt, &p, &v, &a);
    }
    *position = scaled_to_i32(p);
    *velocity = scaled_to_i32(v);
    *acceleration = scaled_to_i32(a);
    *jerk = 0;
}

static int64_t normalized_multiply(int64_t value, int64_t normalized) {
    return value * normalized / NORMALIZED_SCALE;
}

static void build_stop_polynomial(ctraj_axis_profile_t* profile,
                                  ctraj_time_t duration) {
    int64_t* coefficient = profile->coefficient;
    int64_t delta_velocity;
    int64_t delta_acceleration;
    profile->type = CTRAJ_PROFILE_VELOCITY;
    profile->duration = duration;
    coefficient[0] = (int64_t)profile->start_velocity * STATE_SCALE;
    coefficient[1] = mul_div_i64(
        (int64_t)profile->start_acceleration * STATE_SCALE,
        duration, TICKS_PER_SECOND);
    delta_velocity = (int64_t)profile->target_velocity * STATE_SCALE
                   - coefficient[0] - coefficient[1];
    delta_acceleration = mul_div_i64(
        (int64_t)profile->target_acceleration * STATE_SCALE,
        duration, TICKS_PER_SECOND) - coefficient[1];
    coefficient[2] = 3 * delta_velocity - delta_acceleration;
    coefficient[3] = delta_acceleration - 2 * delta_velocity;
    coefficient[4] = 0;
    coefficient[5] = 0;
}

static void sample_stop_polynomial(const ctraj_axis_profile_t* profile,
                                   ctraj_time_t time,
                                   int32_t* position, int32_t* velocity,
                                   int32_t* acceleration, int32_t* jerk) {
    const int64_t* c = profile->coefficient;
    int64_t s = profile->duration == 0 ? 0
        : (int64_t)time * NORMALIZED_SCALE / profile->duration;
    int64_t s2 = normalized_multiply(s, s);
    int64_t s3 = normalized_multiply(s2, s);
    int64_t s4 = normalized_multiply(s3, s);
    int64_t integral =
        normalized_multiply(c[0], s)
        + normalized_multiply(c[1], s2) / 2
        + normalized_multiply(c[2], s3) / 3
        + normalized_multiply(c[3], s4) / 4;
    int64_t velocity_scaled =
        c[0] + normalized_multiply(c[1], s)
        + normalized_multiply(c[2], s2)
        + normalized_multiply(c[3], s3);
    int64_t acceleration_scaled =
        c[1] + normalized_multiply(2 * c[2], s)
        + normalized_multiply(3 * c[3], s2);
    int64_t jerk_scaled =
        2 * c[2] + normalized_multiply(6 * c[3], s);

    *position = clamp_i32((int64_t)profile->start
        + mul_div_i64(integral, profile->duration,
                      TICKS_PER_SECOND * STATE_SCALE));
    *velocity = scaled_to_i32(velocity_scaled);
    *acceleration = profile->duration == 0 ? profile->target_acceleration
        : scaled_to_i32(mul_div_i64(acceleration_scaled,
                                    TICKS_PER_SECOND,
                                    profile->duration));
    *jerk = profile->duration == 0 ? 0
        : scaled_to_i32(mul_div_i64(
            mul_div_i64(jerk_scaled, TICKS_PER_SECOND,
                        profile->duration),
            TICKS_PER_SECOND, profile->duration));
}

static int stop_polynomial_within_limits(
    const ctraj_axis_profile_t* profile,
    int32_t max_velocity, int32_t max_acceleration, int32_t max_jerk,
    unsigned int sample_count) {
    unsigned int sample;
    if (sample_count < 16U) sample_count = 16U;
    for (sample = 0; sample <= sample_count; ++sample) {
        int32_t position;
        int32_t velocity;
        int32_t acceleration;
        int32_t jerk;
        ctraj_time_t time = (ctraj_time_t)(
            (uint64_t)profile->duration * sample / sample_count);
        sample_stop_polynomial(profile, time, &position, &velocity,
                               &acceleration, &jerk);
        (void)position;
        if (abs_i32(velocity) > max_velocity + 1
            || abs_i32(acceleration) > max_acceleration + 1
            || abs_i32(jerk) > max_jerk + 1) return 0;
    }
    return 1;
}

static void sample_linear_velocity(const ctraj_axis_profile_t* profile,
                                   ctraj_time_t time,
                                   int32_t* position, int32_t* velocity,
                                   int32_t* acceleration, int32_t* jerk) {
    int64_t p = (int64_t)profile->start * STATE_SCALE;
    int64_t v = (int64_t)profile->start_velocity * STATE_SCALE;
    int64_t a = (int64_t)profile->acceleration * STATE_SCALE;
    integrate_state(0, time, &p, &v, &a);
    *position = scaled_to_i32(p);
    *velocity = scaled_to_i32(v);
    *acceleration = scaled_to_i32(a);
    *jerk = 0;
}

static void sample_axis(const ctraj_axis_profile_t* profile,
                        ctraj_time_t time,
                        int32_t* position, int32_t* velocity,
                        int32_t* acceleration, int32_t* jerk) {
    if (profile->type != CTRAJ_PROFILE_CONSTANT_ACCELERATION
        && time >= profile->duration) {
        *position = profile->target;
        *velocity = profile->target_velocity;
        *acceleration = profile->target_acceleration;
        *jerk = 0;
    } else if (profile->type == CTRAJ_PROFILE_SCURVE) {
        sample_scurve(profile, time, position, velocity, acceleration, jerk);
    } else if (profile->type == CTRAJ_PROFILE_TRAPEZOIDAL) {
        sample_trapezoidal(profile, time, position, velocity,
                           acceleration, jerk);
    } else if (profile->type == CTRAJ_PROFILE_VELOCITY) {
        sample_stop_polynomial(profile, time, position, velocity,
                               acceleration, jerk);
    } else if (profile->type == CTRAJ_PROFILE_LINEAR_VELOCITY) {
        sample_linear_velocity(profile, time, position, velocity,
                               acceleration, jerk);
    } else {
        int64_t p = (int64_t)profile->start * STATE_SCALE;
        int64_t v = (int64_t)profile->start_velocity * STATE_SCALE;
        int64_t a = (int64_t)profile->start_acceleration * STATE_SCALE;
        integrate_state(0, time, &p, &v, &a);
        *position = scaled_to_i32(p);
        *velocity = scaled_to_i32(v);
        *acceleration = scaled_to_i32(a);
        *jerk = 0;
    }
}

void ctraj_input_init(ctraj_input_t* input, size_t degrees_of_freedom) {
    size_t axis;
    if (input == NULL) return;
    memset(input, 0, sizeof(*input));
    input->degrees_of_freedom = degrees_of_freedom;
    for (axis = 0; axis < degrees_of_freedom && axis < CTRAJ_MAX_DOF; ++axis)
        input->enabled[axis] = 1;
}

void ctraj_output_init(ctraj_output_t* output, size_t degrees_of_freedom) {
    if (output == NULL) return;
    memset(output, 0, sizeof(*output));
    output->degrees_of_freedom = degrees_of_freedom;
}

void ctraj_config_init(ctraj_config_t* config) {
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));
    config->mode = CTRAJ_MODE_EMBEDDED;
    config->maximum_duration = CTRAJ_TIME_SECONDS(3600);
}

ctraj_result_t ctraj_init(ctraj_generator_t* generator,
                          size_t degrees_of_freedom,
                          ctraj_time_t delta_time) {
    ctraj_config_t config;
    ctraj_config_init(&config);
    return ctraj_init_with_config(generator, degrees_of_freedom,
                                  delta_time, &config);
}

ctraj_result_t ctraj_init_with_config(ctraj_generator_t* generator,
                                      size_t degrees_of_freedom,
                                      ctraj_time_t delta_time,
                                      const ctraj_config_t* config) {
    if (generator == NULL || config == NULL || degrees_of_freedom == 0
        || degrees_of_freedom > CTRAJ_MAX_DOF || delta_time == 0
        || config->maximum_duration == 0
        || (config->mode != CTRAJ_MODE_DESKTOP
            && config->mode != CTRAJ_MODE_EMBEDDED))
        return CTRAJ_ERROR_INVALID_INPUT;
    memset(generator, 0, sizeof(*generator));
    generator->degrees_of_freedom = degrees_of_freedom;
    generator->delta_time = delta_time;
    generator->config = *config;
    return CTRAJ_FINISHED;
}

ctraj_result_t ctraj_validate_input(const ctraj_generator_t* generator,
                                    const ctraj_input_t* input,
                                    char* error_message,
                                    size_t error_message_capacity) {
    size_t axis;
    if (generator == NULL || input == NULL
        || input->degrees_of_freedom != generator->degrees_of_freedom) {
        set_error(error_message, error_message_capacity,
                  "generator/input invalid");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->minimum_duration > generator->config.maximum_duration) {
        set_error(error_message, error_message_capacity,
                  "minimum_duration exceeds maximum_duration");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->control_interface != CTRAJ_CONTROL_POSITION
        && input->control_interface != CTRAJ_CONTROL_VELOCITY) {
        set_error(error_message, error_message_capacity,
                  "control_interface invalid");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->position_profile != CTRAJ_POSITION_PROFILE_S_CURVE
        && input->position_profile != CTRAJ_POSITION_PROFILE_TRAPEZOIDAL) {
        set_error(error_message, error_message_capacity,
                  "position_profile invalid");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->velocity_profile != CTRAJ_VELOCITY_PROFILE_POLYNOMIAL
        && input->velocity_profile != CTRAJ_VELOCITY_PROFILE_LINEAR) {
        set_error(error_message, error_message_capacity,
                  "velocity_profile invalid");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->control_interface == CTRAJ_CONTROL_VELOCITY
        && input->velocity_profile != CTRAJ_VELOCITY_PROFILE_LINEAR) {
        set_error(error_message, error_message_capacity,
                  "INT32 supports linear velocity mode only");
        return CTRAJ_ERROR_UNSUPPORTED;
    }
    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        if (!input->enabled[axis]) continue;
        if (input->max_acceleration[axis] <= 0
            || (input->control_interface == CTRAJ_CONTROL_POSITION
                && (input->max_velocity[axis] <= 0
                    || input->max_jerk[axis] <= 0))) {
            set_error(error_message, error_message_capacity,
                      "motion limits must be positive");
            return CTRAJ_ERROR_INVALID_INPUT;
        }
        /*
         * INT32 sampling rounds scaled internal states to whole motion units.
         * Therefore a state generated by this library can land one unit above
         * a configured limit (for example 52767.5 -> 52768 pulse/s).  Accept
         * that single-unit quantization error so the next online replan does
         * not reject the library's own output.
         */
        if (input->control_interface == CTRAJ_CONTROL_POSITION
            && ((int64_t)abs_i32(input->current_velocity[axis])
                    > (int64_t)input->max_velocity[axis] + 1
                || (int64_t)abs_i32(input->target_velocity[axis])
                    > (int64_t)input->max_velocity[axis] + 1
                || (int64_t)abs_i32(input->current_acceleration[axis])
                    > (int64_t)input->max_acceleration[axis] + 1
                || (int64_t)abs_i32(input->target_acceleration[axis])
                    > (int64_t)input->max_acceleration[axis] + 1)) {
            set_error(error_message, error_message_capacity,
                      "boundary exceeds limits");
            return CTRAJ_ERROR_INVALID_INPUT;
        }
    }
    set_error(error_message, error_message_capacity, "");
    return CTRAJ_FINISHED;
}

static unsigned int fixed_samples(const ctraj_generator_t* generator) {
    if (generator->config.constraint_samples > 0U)
        return generator->config.constraint_samples;
    return generator->config.mode == CTRAJ_MODE_EMBEDDED ? 32U : 128U;
}

static int plan_stop_profile(const ctraj_generator_t* generator,
                             const ctraj_input_t* input,
                             size_t axis,
                             ctraj_axis_profile_t* profile) {
    ctraj_time_t duration;
    unsigned int iteration;
    fill_boundary(profile, input, axis);
    profile->target_velocity = 0;
    profile->target_acceleration = 0;
    if (profile->start_velocity == 0 && profile->start_acceleration == 0) {
        profile->type = CTRAJ_PROFILE_VELOCITY;
        profile->target = profile->start;
        return 1;
    }
    duration = generator->delta_time;
    duration = max_time(duration, clamp_time_u64(ceil_div_u64(
        2 * (uint64_t)abs_i32(profile->start_velocity)
            * TICKS_PER_SECOND,
        (uint64_t)input->max_acceleration[axis])));
    duration = max_time(duration, clamp_time_u64(ceil_div_u64(
        2 * (uint64_t)abs_i32(profile->start_acceleration)
            * TICKS_PER_SECOND,
        (uint64_t)input->max_jerk[axis])));

    for (iteration = 0; iteration < 160U; ++iteration) {
        int32_t p;
        int32_t v;
        int32_t a;
        int32_t j;
        build_stop_polynomial(profile, duration);
        if (stop_polynomial_within_limits(
                profile, input->max_velocity[axis],
                input->max_acceleration[axis],
                input->max_jerk[axis], fixed_samples(generator))) {
            sample_stop_polynomial(profile, duration, &p, &v, &a, &j);
            profile->target = p;
            return 1;
        }
        duration = clamp_time_u64(
            ceil_div_u64((uint64_t)duration * 11, 10));
        if (duration >= generator->config.maximum_duration) return 0;
    }
    return 0;
}

static ctraj_result_t plan_stop_then_scurve(
    ctraj_generator_t* generator,
    const ctraj_input_t* input) {
    size_t axis;
    ctraj_time_t stop_duration = 0;
    ctraj_time_t move_duration = 0;

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* stop = &generator->axis[axis];
        memset(&generator->second_axis[axis], 0,
               sizeof(generator->second_axis[axis]));
        if (!input->enabled[axis]) {
            fill_boundary(stop, input, axis);
            stop->type = CTRAJ_PROFILE_CONSTANT_ACCELERATION;
            continue;
        }
        if (input->target_velocity[axis] != 0
            || input->target_acceleration[axis] != 0)
            return CTRAJ_ERROR_UNSUPPORTED;
        if (!plan_stop_profile(generator, input, axis, stop))
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
        stop_duration = max_time(stop_duration, stop->duration);
    }

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* move = &generator->second_axis[axis];
        const ctraj_axis_profile_t* stop = &generator->axis[axis];
        if (!input->enabled[axis]) continue;
        move->start = stop->target;
        move->target = input->target_position[axis];
        move->direction = move->target < move->start ? -1 : 1;
        calculate_scurve(move,
                         abs_difference_i32(move->target, move->start),
                         input->max_velocity[axis],
                         input->max_acceleration[axis],
                         input->max_jerk[axis]);
        move_duration = max_time(move_duration, move->duration);
    }

    if (input->minimum_duration > stop_duration)
        move_duration = max_time(
            move_duration, input->minimum_duration - stop_duration);
    for (axis = 0; axis < generator->degrees_of_freedom; ++axis)
        if (input->enabled[axis])
            synchronize_scurve(&generator->second_axis[axis],
                               move_duration);
    generator->second_phase_start = stop_duration;
    generator->duration = stop_duration + move_duration;
    generator->multi_phase = 1;
    return generator->duration > generator->config.maximum_duration
        ? CTRAJ_ERROR_TRAJECTORY_DURATION : CTRAJ_WORKING;
}

static ctraj_result_t plan_stop_then_trapezoidal(
    ctraj_generator_t* generator,
    const ctraj_input_t* input) {
    size_t axis;
    ctraj_time_t stop_duration = 0;
    ctraj_time_t move_duration = 0;

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* stop = &generator->axis[axis];
        memset(&generator->second_axis[axis], 0,
               sizeof(generator->second_axis[axis]));
        if (!input->enabled[axis]) {
            fill_boundary(stop, input, axis);
            stop->type = CTRAJ_PROFILE_CONSTANT_ACCELERATION;
            continue;
        }
        if (input->target_velocity[axis] != 0
            || input->target_acceleration[axis] != 0)
            return CTRAJ_ERROR_UNSUPPORTED;
        fill_boundary(stop, input, axis);
        stop_duration = max_time(stop_duration, clamp_time_u64(
            ceil_div_u64((uint64_t)abs_i32(stop->start_velocity)
                         * TICKS_PER_SECOND,
                         (uint64_t)input->max_acceleration[axis])));
    }

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* stop = &generator->axis[axis];
        ctraj_axis_profile_t* move = &generator->second_axis[axis];
        if (!input->enabled[axis]) continue;
        stop->type = CTRAJ_PROFILE_LINEAR_VELOCITY;
        stop->target_velocity = 0;
        stop->target_acceleration = 0;
        stop->duration = stop_duration;
        if (stop_duration == 0) {
            stop->acceleration = 0;
            stop->target = stop->start;
        } else {
            stop->acceleration = clamp_i32(
                -(int64_t)stop->start_velocity
                * (int64_t)TICKS_PER_SECOND / stop_duration);
            stop->target = clamp_i32((int64_t)stop->start
                + (int64_t)stop->start_velocity * stop_duration
                  / (2 * (int64_t)TICKS_PER_SECOND));
        }
        move->start = stop->target;
        move->target = input->target_position[axis];
        move->direction = move->target < move->start ? -1 : 1;
        calculate_trapezoidal(
            move, abs_difference_i32(move->target, move->start),
            input->max_velocity[axis], input->max_acceleration[axis]);
        move_duration = max_time(move_duration, move->duration);
    }

    if (input->minimum_duration > stop_duration)
        move_duration = max_time(
            move_duration, input->minimum_duration - stop_duration);
    for (axis = 0; axis < generator->degrees_of_freedom; ++axis)
        if (input->enabled[axis])
            synchronize_trapezoidal(&generator->second_axis[axis],
                                    move_duration);
    generator->second_phase_start = stop_duration;
    generator->duration = stop_duration + move_duration;
    generator->multi_phase = 1;
    return generator->duration > generator->config.maximum_duration
        ? CTRAJ_ERROR_TRAJECTORY_DURATION : CTRAJ_WORKING;
}

ctraj_result_t ctraj_plan(ctraj_generator_t* generator,
                          const ctraj_input_t* input) {
    size_t axis;
    int all_at_rest = 1;
    ctraj_result_t result = ctraj_validate_input(generator, input, NULL, 0);
    if (result < 0) return result;

    generator->duration = input->minimum_duration;
    generator->time = 0;
    generator->update_count = 0;
    generator->planned = 0;
    generator->multi_phase = 0;
    generator->second_phase_start = 0;

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* profile = &generator->axis[axis];
        fill_boundary(profile, input, axis);
        if (!input->enabled[axis]) {
            profile->type = CTRAJ_PROFILE_CONSTANT_ACCELERATION;
            continue;
        }
        if (input->control_interface == CTRAJ_CONTROL_VELOCITY) {
            uint64_t difference =
                abs_difference_i32(profile->target_velocity,
                                   profile->start_velocity);
            profile->type = CTRAJ_PROFILE_LINEAR_VELOCITY;
            profile->duration = clamp_time_u64(ceil_div_u64(
                difference * TICKS_PER_SECOND,
                (uint64_t)input->max_acceleration[axis]));
            generator->duration =
                max_time(generator->duration, profile->duration);
        } else {
            if (profile->target_velocity != 0
                || profile->target_acceleration != 0)
                return CTRAJ_ERROR_UNSUPPORTED;
            if (!profile_at_rest(profile)) all_at_rest = 0;
        }
    }

    if (input->control_interface == CTRAJ_CONTROL_POSITION
        && !all_at_rest) {
        result = input->position_profile
                 == CTRAJ_POSITION_PROFILE_TRAPEZOIDAL
            ? plan_stop_then_trapezoidal(generator, input)
            : plan_stop_then_scurve(generator, input);
        if (result < 0) return result;
    } else if (input->control_interface == CTRAJ_CONTROL_POSITION) {
        for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
            ctraj_axis_profile_t* profile = &generator->axis[axis];
            if (!input->enabled[axis]) continue;
            if (input->position_profile
                == CTRAJ_POSITION_PROFILE_TRAPEZOIDAL)
                calculate_trapezoidal(
                    profile,
                    abs_difference_i32(profile->target, profile->start),
                    input->max_velocity[axis],
                    input->max_acceleration[axis]);
            else
                calculate_scurve(
                    profile,
                    abs_difference_i32(profile->target, profile->start),
                    input->max_velocity[axis],
                    input->max_acceleration[axis],
                    input->max_jerk[axis]);
            generator->duration =
                max_time(generator->duration, profile->duration);
        }
        if (generator->duration > generator->config.maximum_duration)
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
        for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
            ctraj_axis_profile_t* profile = &generator->axis[axis];
            if (!input->enabled[axis]) profile->duration = generator->duration;
            else if (profile->type == CTRAJ_PROFILE_TRAPEZOIDAL)
                synchronize_trapezoidal(profile, generator->duration);
            else synchronize_scurve(profile, generator->duration);
        }
    } else {
        if (generator->duration > generator->config.maximum_duration)
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
        for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
            ctraj_axis_profile_t* profile = &generator->axis[axis];
            if (!input->enabled[axis]) profile->duration = generator->duration;
            else {
                profile->duration = generator->duration;
                profile->acceleration = generator->duration == 0 ? 0
                    : clamp_i32(
                        (int64_t)(profile->target_velocity
                                  - profile->start_velocity)
                        * (int64_t)TICKS_PER_SECOND
                        / generator->duration);
                profile->target = clamp_i32((int64_t)profile->start
                    + (int64_t)(profile->start_velocity
                                + profile->target_velocity)
                      * generator->duration
                      / (2 * (int64_t)TICKS_PER_SECOND));
            }
        }
    }

    generator->planned_input = *input;
    generator->planned = 1;
    return generator->duration == 0 ? CTRAJ_FINISHED : CTRAJ_WORKING;
}

ctraj_result_t ctraj_sample(const ctraj_generator_t* generator,
                            ctraj_time_t time,
                            ctraj_output_t* output) {
    size_t axis;
    ctraj_time_t clamped_time;
    if (generator == NULL || output == NULL || !generator->planned)
        return CTRAJ_ERROR_NOT_PLANNED;
    clamped_time = min_time(time, generator->duration);
    ctraj_output_init(output, generator->degrees_of_freedom);
    output->time = clamped_time;
    output->duration = generator->duration;

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        const ctraj_axis_profile_t* profile = &generator->axis[axis];
        ctraj_time_t profile_time = clamped_time;
        if (generator->multi_phase
            && generator->planned_input.enabled[axis]
            && clamped_time >= generator->second_phase_start) {
            profile = &generator->second_axis[axis];
            profile_time = clamped_time - generator->second_phase_start;
        }
        sample_axis(profile, profile_time,
                    &output->new_position[axis],
                    &output->new_velocity[axis],
                    &output->new_acceleration[axis],
                    &output->new_jerk[axis]);
    }
    return clamped_time >= generator->duration
        ? CTRAJ_FINISHED : CTRAJ_WORKING;
}

ctraj_result_t ctraj_update(ctraj_generator_t* generator,
                            ctraj_output_t* output) {
    uint64_t time;
    if (generator == NULL || !generator->planned)
        return CTRAJ_ERROR_NOT_PLANNED;
    ++generator->update_count;
    time = (uint64_t)generator->update_count * generator->delta_time;
    generator->time = min_time(clamp_time_u64(time), generator->duration);
    return ctraj_sample(generator, generator->time, output);
}

static int state_difference_exceeds(int32_t a, int32_t b,
                                    int32_t tolerance) {
    int64_t difference = (int64_t)a - b;
    if (difference < 0) difference = -difference;
    return difference > tolerance;
}

static int input_changed(const ctraj_generator_t* generator,
                         const ctraj_input_t* input) {
    size_t axis;
    ctraj_output_t expected;
    const ctraj_input_t* old = &generator->planned_input;
    if (!generator->planned
        || input->degrees_of_freedom != old->degrees_of_freedom
        || input->control_interface != old->control_interface
        || input->position_profile != old->position_profile
        || input->velocity_profile != old->velocity_profile
        || input->minimum_duration != old->minimum_duration)
        return 1;
    if (ctraj_sample(generator, generator->time, &expected) < 0) return 1;

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        if (input->enabled[axis] != old->enabled[axis]
            || input->target_position[axis] != old->target_position[axis]
            || input->target_velocity[axis] != old->target_velocity[axis]
            || input->target_acceleration[axis] != old->target_acceleration[axis]
            || input->max_velocity[axis] != old->max_velocity[axis]
            || input->max_acceleration[axis] != old->max_acceleration[axis]
            || input->max_jerk[axis] != old->max_jerk[axis]
            || state_difference_exceeds(
                input->current_velocity[axis],
                expected.new_velocity[axis], 1)
            || state_difference_exceeds(
                input->current_acceleration[axis],
                expected.new_acceleration[axis], 1)
            || (input->control_interface == CTRAJ_CONTROL_POSITION
                && state_difference_exceeds(
                    input->current_position[axis],
                    expected.new_position[axis], 1)))
            return 1;
    }
    return 0;
}

ctraj_result_t ctraj_update_online(ctraj_generator_t* generator,
                                   const ctraj_input_t* input,
                                   ctraj_output_t* output) {
    int changed;
    ctraj_result_t result;
    if (generator == NULL || input == NULL || output == NULL)
        return CTRAJ_ERROR_INVALID_INPUT;
    changed = input_changed(generator, input);
    if (changed) {
        result = ctraj_plan(generator, input);
        if (result < 0) return result;
    }
    result = ctraj_update(generator, output);
    output->new_calculation = changed;
    return result;
}

void ctraj_pass_output_to_input(const ctraj_output_t* output,
                                ctraj_input_t* input) {
    size_t axis;
    size_t count;
    if (output == NULL || input == NULL) return;
    count = output->degrees_of_freedom < input->degrees_of_freedom
        ? output->degrees_of_freedom : input->degrees_of_freedom;
    for (axis = 0; axis < count; ++axis) {
        input->current_position[axis] = output->new_position[axis];
        input->current_velocity[axis] = output->new_velocity[axis];
        input->current_acceleration[axis] = output->new_acceleration[axis];
    }
}

ctraj_time_t ctraj_get_duration(const ctraj_generator_t* generator) {
    return generator != NULL && generator->planned ? generator->duration : 0;
}

const char* ctraj_result_string(ctraj_result_t result) {
    switch (result) {
        case CTRAJ_ERROR_INVALID_INPUT: return "invalid input";
        case CTRAJ_ERROR_TRAJECTORY_DURATION:
            return "trajectory duration error";
        case CTRAJ_ERROR_UNSUPPORTED:
            return "unsupported in this numeric backend";
        case CTRAJ_ERROR_NOT_PLANNED: return "trajectory not planned";
        case CTRAJ_ERROR: return "error";
        case CTRAJ_WORKING: return "working";
        case CTRAJ_FINISHED: return "finished";
        default: return "unknown result";
    }
}
#else
#include <math.h>
#include <string.h>

#if CTRAJ_REAL_IS_FLOAT
#define ctraj_abs fabsf
#define ctraj_max fmaxf
#define ctraj_min fminf
#define ctraj_sqrt sqrtf
#define ctraj_cbrt cbrtf
#define CTRAJ_EPSILON CTRAJ_REAL(1e-7)
#define CTRAJ_STATE_TOLERANCE CTRAJ_REAL(1e-6)
#define CTRAJ_LIMIT_TOLERANCE CTRAJ_REAL(1e-5)
#else
#define ctraj_abs fabs
#define ctraj_max fmax
#define ctraj_min fmin
#define ctraj_sqrt sqrt
#define ctraj_cbrt cbrt
#define CTRAJ_EPSILON CTRAJ_REAL(1e-12)
#define CTRAJ_STATE_TOLERANCE CTRAJ_REAL(1e-8)
#define CTRAJ_LIMIT_TOLERANCE CTRAJ_REAL(1e-10)
#endif
#define CTRAJ_DESKTOP_LIMIT_SAMPLES 1024U
#define CTRAJ_EMBEDDED_LIMIT_SAMPLES 128U
#define CTRAJ_DESKTOP_SEARCH_ITERATIONS 60U
#define CTRAJ_EMBEDDED_SEARCH_ITERATIONS 24U
#define CTRAJ_DEFAULT_MAX_DURATION CTRAJ_REAL(1000000.0)

static void set_error(char* message, size_t capacity, const char* text) {
    size_t index = 0;
    if (message != NULL && capacity > 0) {
        while (index + 1 < capacity && text[index] != '\0') {
            message[index] = text[index];
            ++index;
        }
        message[index] = '\0';
    }
}

static unsigned int constraint_samples(const ctraj_generator_t* generator) {
    if (generator->config.constraint_samples > 0U) {
        return generator->config.constraint_samples;
    }
    return generator->config.mode == CTRAJ_MODE_EMBEDDED
        ? CTRAJ_EMBEDDED_LIMIT_SAMPLES : CTRAJ_DESKTOP_LIMIT_SAMPLES;
}

static unsigned int search_iterations(const ctraj_generator_t* generator) {
    if (generator->config.duration_search_iterations > 0U) {
        return generator->config.duration_search_iterations;
    }
    return generator->config.mode == CTRAJ_MODE_EMBEDDED
        ? CTRAJ_EMBEDDED_SEARCH_ITERATIONS : CTRAJ_DESKTOP_SEARCH_ITERATIONS;
}

static int nearly_zero(ctraj_real_t value) {
    return ctraj_abs(value) <= CTRAJ_EPSILON;
}

static int values_differ(ctraj_real_t lhs, ctraj_real_t rhs, ctraj_real_t tolerance) {
    const ctraj_real_t scale = ctraj_max(CTRAJ_REAL(1.0), ctraj_max(ctraj_abs(lhs), ctraj_abs(rhs)));
    return ctraj_abs(lhs - rhs) > tolerance * scale;
}

static void integrate(ctraj_real_t jerk,
                      ctraj_real_t dt,
                      ctraj_real_t* position,
                      ctraj_real_t* velocity,
                      ctraj_real_t* acceleration) {
    const ctraj_real_t dt2 = dt * dt;
    const ctraj_real_t dt3 = dt2 * dt;
    *position += *velocity * dt + CTRAJ_REAL(0.5) * *acceleration * dt2 + jerk * dt3 / CTRAJ_REAL(6.0);
    *velocity += *acceleration * dt + CTRAJ_REAL(0.5) * jerk * dt2;
    *acceleration += jerk * dt;
}

static void calculate_fastest_scurve(ctraj_axis_profile_t* profile,
                                     ctraj_real_t distance,
                                     ctraj_real_t max_velocity,
                                     ctraj_real_t max_acceleration,
                                     ctraj_real_t max_jerk) {
    ctraj_real_t tj_velocity;
    ctraj_real_t ta_velocity;
    ctraj_real_t distance_to_velocity;
    const ctraj_real_t tj_acceleration = max_acceleration / max_jerk;
    const ctraj_real_t velocity_at_acceleration = max_acceleration * tj_acceleration;

    profile->type = CTRAJ_PROFILE_SCURVE;
    if (distance <= CTRAJ_EPSILON) {
        profile->jerk = CTRAJ_REAL(0.0);
        profile->duration = CTRAJ_REAL(0.0);
        return;
    }

    if (max_velocity >= velocity_at_acceleration) {
        tj_velocity = tj_acceleration;
        ta_velocity = max_velocity / max_acceleration - tj_velocity;
    } else {
        tj_velocity = ctraj_sqrt(max_velocity / max_jerk);
        ta_velocity = CTRAJ_REAL(0.0);
    }

    distance_to_velocity = max_velocity * (CTRAJ_REAL(2.0) * tj_velocity + ta_velocity);
    profile->jerk = max_jerk;

    if (distance >= distance_to_velocity - CTRAJ_EPSILON) {
        profile->jerk_time = tj_velocity;
        profile->acceleration_time = ta_velocity;
        profile->cruise_time = ctraj_max(CTRAJ_REAL(0.0),
                                    (distance - distance_to_velocity) / max_velocity);
    } else {
        const ctraj_real_t distance_to_acceleration =
            CTRAJ_REAL(2.0) * max_acceleration * tj_acceleration * tj_acceleration;

        if (distance < distance_to_acceleration) {
            profile->jerk_time = ctraj_cbrt(distance / (CTRAJ_REAL(2.0) * max_jerk));
            profile->acceleration_time = CTRAJ_REAL(0.0);
        } else {
            profile->jerk_time = tj_acceleration;
            profile->acceleration_time =
                CTRAJ_REAL(0.5) * (-CTRAJ_REAL(3.0) * tj_acceleration
                       + ctraj_sqrt(tj_acceleration * tj_acceleration
                              + CTRAJ_REAL(4.0) * distance / max_acceleration));
        }
    }

    profile->duration = CTRAJ_REAL(4.0) * profile->jerk_time
                      + CTRAJ_REAL(2.0) * profile->acceleration_time
                      + profile->cruise_time;
}

static void synchronize_scurve(ctraj_axis_profile_t* profile, ctraj_real_t duration) {
    ctraj_real_t scale;
    if (profile->duration <= CTRAJ_EPSILON || duration <= profile->duration) {
        return;
    }

    scale = duration / profile->duration;
    profile->jerk_time *= scale;
    profile->acceleration_time *= scale;
    profile->cruise_time *= scale;
    profile->jerk /= scale * scale * scale;
    profile->duration = duration;
}

static void calculate_fastest_trapezoidal(ctraj_axis_profile_t* profile,
                                           ctraj_real_t distance,
                                           ctraj_real_t max_velocity,
                                           ctraj_real_t max_acceleration) {
    const ctraj_real_t acceleration_time = max_velocity / max_acceleration;
    const ctraj_real_t acceleration_distance =
        max_acceleration * acceleration_time * acceleration_time;

    profile->type = CTRAJ_PROFILE_TRAPEZOIDAL;
    profile->acceleration = max_acceleration;
    if (distance <= CTRAJ_EPSILON) {
        profile->duration = CTRAJ_REAL(0.0);
        return;
    }

    if (distance >= acceleration_distance - CTRAJ_EPSILON) {
        profile->acceleration_time = acceleration_time;
        profile->cruise_time = ctraj_max(
            CTRAJ_REAL(0.0),
            (distance - acceleration_distance) / max_velocity);
    } else {
        profile->acceleration_time = ctraj_sqrt(distance / max_acceleration);
        profile->cruise_time = CTRAJ_REAL(0.0);
    }
    profile->duration = CTRAJ_REAL(2.0) * profile->acceleration_time
                      + profile->cruise_time;
}

static void synchronize_trapezoidal(ctraj_axis_profile_t* profile,
                                    ctraj_real_t duration) {
    ctraj_real_t scale;
    if (profile->duration <= CTRAJ_EPSILON || duration <= profile->duration) {
        return;
    }

    scale = duration / profile->duration;
    profile->acceleration_time *= scale;
    profile->cruise_time *= scale;
    profile->acceleration /= scale * scale;
    profile->duration = duration;
}

static void build_polynomial(ctraj_axis_profile_t* profile,
                             ctraj_real_t duration) {
    ctraj_real_t* c = profile->coefficient;
    ctraj_real_t delta_position;
    ctraj_real_t delta_velocity;
    ctraj_real_t delta_acceleration;

    profile->type = CTRAJ_PROFILE_POLYNOMIAL;
    profile->duration = duration;
    c[0] = profile->start;
    c[1] = profile->start_velocity * duration;
    c[2] = CTRAJ_REAL(0.5) * profile->start_acceleration * duration * duration;

    delta_position = profile->target - c[0] - c[1] - c[2];
    delta_velocity = profile->target_velocity * duration - c[1] - CTRAJ_REAL(2.0) * c[2];
    delta_acceleration =
        profile->target_acceleration * duration * duration - CTRAJ_REAL(2.0) * c[2];

    c[3] = CTRAJ_REAL(10.0) * delta_position - CTRAJ_REAL(4.0) * delta_velocity
         + CTRAJ_REAL(0.5) * delta_acceleration;
    c[4] = -CTRAJ_REAL(15.0) * delta_position + CTRAJ_REAL(7.0) * delta_velocity
         - delta_acceleration;
    c[5] = CTRAJ_REAL(6.0) * delta_position - CTRAJ_REAL(3.0) * delta_velocity
         + CTRAJ_REAL(0.5) * delta_acceleration;
}

static void evaluate_polynomial(const ctraj_axis_profile_t* profile,
                                ctraj_real_t time,
                                ctraj_real_t* position,
                                ctraj_real_t* velocity,
                                ctraj_real_t* acceleration,
                                ctraj_real_t* jerk) {
    const ctraj_real_t duration = profile->duration;
    const ctraj_real_t s = time / duration;
    const ctraj_real_t* c = profile->coefficient;

    *position = c[0] + s * (c[1] + s * (c[2] + s * (c[3]
              + s * (c[4] + s * c[5]))));
    *velocity = (c[1] + s * (CTRAJ_REAL(2.0) * c[2] + s * (CTRAJ_REAL(3.0) * c[3]
              + s * (CTRAJ_REAL(4.0) * c[4] + s * CTRAJ_REAL(5.0) * c[5])))) / duration;
    *acceleration = (CTRAJ_REAL(2.0) * c[2] + s * (CTRAJ_REAL(6.0) * c[3]
                  + s * (CTRAJ_REAL(12.0) * c[4] + s * CTRAJ_REAL(20.0) * c[5])))
                  / (duration * duration);
    *jerk = (CTRAJ_REAL(6.0) * c[3] + s * (CTRAJ_REAL(24.0) * c[4] + s * CTRAJ_REAL(60.0) * c[5]))
          / (duration * duration * duration);
}

static void build_velocity_polynomial(ctraj_axis_profile_t* profile,
                                      ctraj_real_t duration) {
    ctraj_real_t* c = profile->coefficient;
    ctraj_real_t delta_velocity;
    ctraj_real_t delta_acceleration;

    profile->type = CTRAJ_PROFILE_VELOCITY;
    profile->duration = duration;
    c[0] = profile->start_velocity;
    c[1] = profile->start_acceleration * duration;
    delta_velocity = profile->target_velocity - c[0] - c[1];
    delta_acceleration = profile->target_acceleration * duration - c[1];
    c[2] = CTRAJ_REAL(3.0) * delta_velocity - delta_acceleration;
    c[3] = delta_acceleration - CTRAJ_REAL(2.0) * delta_velocity;
    c[4] = CTRAJ_REAL(0.0);
    c[5] = CTRAJ_REAL(0.0);
}

static void evaluate_velocity_polynomial(const ctraj_axis_profile_t* profile,
                                         ctraj_real_t time,
                                         ctraj_real_t* position,
                                         ctraj_real_t* velocity,
                                         ctraj_real_t* acceleration,
                                         ctraj_real_t* jerk) {
    const ctraj_real_t duration = profile->duration;
    const ctraj_real_t s = time / duration;
    const ctraj_real_t s2 = s * s;
    const ctraj_real_t s3 = s2 * s;
    const ctraj_real_t* c = profile->coefficient;

    *position = profile->start + duration
              * (c[0] * s + CTRAJ_REAL(0.5) * c[1] * s2
                 + c[2] * s3 / CTRAJ_REAL(3.0) + CTRAJ_REAL(0.25) * c[3] * s3 * s);
    *velocity = c[0] + c[1] * s + c[2] * s2 + c[3] * s3;
    *acceleration = (c[1] + CTRAJ_REAL(2.0) * c[2] * s + CTRAJ_REAL(3.0) * c[3] * s2)
                  / duration;
    *jerk = (CTRAJ_REAL(2.0) * c[2] + CTRAJ_REAL(6.0) * c[3] * s) / (duration * duration);
}

static int polynomial_within_limits(const ctraj_axis_profile_t* profile,
                                    ctraj_real_t max_velocity,
                                    ctraj_real_t max_acceleration,
                                    ctraj_real_t max_jerk,
                                    unsigned int sample_count) {
    unsigned int sample;
    const ctraj_real_t velocity_limit =
        max_velocity * (CTRAJ_REAL(1.0) + CTRAJ_LIMIT_TOLERANCE);
    const ctraj_real_t acceleration_limit =
        max_acceleration * (CTRAJ_REAL(1.0) + CTRAJ_LIMIT_TOLERANCE);
    const ctraj_real_t jerk_limit =
        max_jerk * (CTRAJ_REAL(1.0) + CTRAJ_LIMIT_TOLERANCE);

    for (sample = 0; sample <= sample_count; ++sample) {
        ctraj_real_t position;
        ctraj_real_t velocity;
        ctraj_real_t acceleration;
        ctraj_real_t jerk;
        const ctraj_real_t time = profile->duration
                          * (ctraj_real_t)sample / (ctraj_real_t)sample_count;
        evaluate_polynomial(profile, time,
                            &position, &velocity, &acceleration, &jerk);
        (void)position;
        if (ctraj_abs(velocity) > velocity_limit
            || ctraj_abs(acceleration) > acceleration_limit
            || ctraj_abs(jerk) > jerk_limit) {
            return 0;
        }
    }
    return 1;
}

static int velocity_polynomial_within_limits(const ctraj_axis_profile_t* profile,
                                             ctraj_real_t max_acceleration,
                                             ctraj_real_t max_jerk,
                                             unsigned int sample_count) {
    const ctraj_real_t* c = profile->coefficient;
    const ctraj_real_t duration = profile->duration;
    const ctraj_real_t duration2 = duration * duration;
    const ctraj_real_t acceleration_limit =
        max_acceleration * (CTRAJ_REAL(1.0) + CTRAJ_LIMIT_TOLERANCE);
    const ctraj_real_t jerk_limit =
        max_jerk * (CTRAJ_REAL(1.0) + CTRAJ_LIMIT_TOLERANCE);
    const ctraj_real_t acceleration_start = c[1] / duration;
    const ctraj_real_t acceleration_end = (c[1] + CTRAJ_REAL(2.0) * c[2] + CTRAJ_REAL(3.0) * c[3])
                                  / duration;
    const ctraj_real_t jerk_start = CTRAJ_REAL(2.0) * c[2] / duration2;
    const ctraj_real_t jerk_end = (CTRAJ_REAL(2.0) * c[2] + CTRAJ_REAL(6.0) * c[3]) / duration2;
    ctraj_real_t acceleration_extreme = CTRAJ_REAL(0.0);
    ctraj_real_t extreme_s = -CTRAJ_REAL(1.0);

    (void)sample_count;
    if (ctraj_abs(c[3]) > CTRAJ_EPSILON) {
        extreme_s = -c[2] / (CTRAJ_REAL(3.0) * c[3]);
    }
    if (extreme_s > CTRAJ_REAL(0.0) && extreme_s < CTRAJ_REAL(1.0)) {
        acceleration_extreme =
            (c[1] + CTRAJ_REAL(2.0) * c[2] * extreme_s
             + CTRAJ_REAL(3.0) * c[3] * extreme_s * extreme_s) / duration;
    }

    return ctraj_abs(acceleration_start) <= acceleration_limit
        && ctraj_abs(acceleration_end) <= acceleration_limit
        && (extreme_s <= CTRAJ_REAL(0.0) || extreme_s >= CTRAJ_REAL(1.0)
            || ctraj_abs(acceleration_extreme) <= acceleration_limit)
        && ctraj_abs(jerk_start) <= jerk_limit
        && ctraj_abs(jerk_end) <= jerk_limit;
}

static ctraj_real_t velocity_polynomial_at_s(const ctraj_axis_profile_t* profile,
                                       ctraj_real_t s) {
    const ctraj_real_t* c = profile->coefficient;
    return c[0] + s * (c[1] + s * (c[2] + s * c[3]));
}

static int velocity_polynomial_within_velocity_limit(
    const ctraj_axis_profile_t* profile,
    ctraj_real_t max_velocity) {
    const ctraj_real_t* c = profile->coefficient;
    const ctraj_real_t limit =
        max_velocity * (CTRAJ_REAL(1.0) + CTRAJ_LIMIT_TOLERANCE);
    const ctraj_real_t quadratic = CTRAJ_REAL(3.0) * c[3];
    const ctraj_real_t linear = CTRAJ_REAL(2.0) * c[2];
    const ctraj_real_t constant = c[1];
    ctraj_real_t roots[2];
    size_t root_count = 0;
    size_t index;

    if (ctraj_abs(velocity_polynomial_at_s(profile, CTRAJ_REAL(0.0))) > limit
        || ctraj_abs(velocity_polynomial_at_s(profile, CTRAJ_REAL(1.0))) > limit) {
        return 0;
    }

    if (ctraj_abs(quadratic) <= CTRAJ_EPSILON) {
        if (ctraj_abs(linear) > CTRAJ_EPSILON) {
            roots[root_count++] = -constant / linear;
        }
    } else {
        const ctraj_real_t discriminant = linear * linear
                                  - CTRAJ_REAL(4.0) * quadratic * constant;
        if (discriminant >= CTRAJ_REAL(0.0)) {
            const ctraj_real_t square_root = ctraj_sqrt(discriminant);
            roots[root_count++] = (-linear - square_root) / (CTRAJ_REAL(2.0) * quadratic);
            roots[root_count++] = (-linear + square_root) / (CTRAJ_REAL(2.0) * quadratic);
        }
    }

    for (index = 0; index < root_count; ++index) {
        if (roots[index] > CTRAJ_REAL(0.0) && roots[index] < CTRAJ_REAL(1.0)
            && ctraj_abs(velocity_polynomial_at_s(profile, roots[index])) > limit) {
            return 0;
        }
    }
    return 1;
}

static void fill_axis_boundary(ctraj_axis_profile_t* profile,
                               const ctraj_input_t* input,
                               size_t axis) {
    memset(profile, 0, sizeof(*profile));
    profile->start = input->current_position[axis];
    profile->start_velocity = input->current_velocity[axis];
    profile->start_acceleration = input->current_acceleration[axis];
    profile->target = input->target_position[axis];
    profile->target_velocity = input->target_velocity[axis];
    profile->target_acceleration = input->target_acceleration[axis];
    profile->direction = profile->target < profile->start ? -CTRAJ_REAL(1.0) : CTRAJ_REAL(1.0);
}

static int polynomial_duration_is_feasible(ctraj_generator_t* generator,
                                           const ctraj_input_t* input,
                                           ctraj_real_t duration,
                                           int store_profiles) {
    size_t axis;
    if (duration <= CTRAJ_EPSILON) {
        return 0;
    }

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t profile;
        if (!input->enabled[axis]) {
            continue;
        }
        fill_axis_boundary(&profile, input, axis);
        if (input->control_interface == CTRAJ_CONTROL_VELOCITY) {
            build_velocity_polynomial(&profile, duration);
            if (!velocity_polynomial_within_limits(&profile,
                                                   input->max_acceleration[axis],
                                                   input->max_jerk[axis],
                                                   constraint_samples(generator))) {
                return 0;
            }
        } else {
            build_polynomial(&profile, duration);
            if (!polynomial_within_limits(&profile,
                                          input->max_velocity[axis],
                                          input->max_acceleration[axis],
                                          input->max_jerk[axis],
                                          constraint_samples(generator))) {
                return 0;
            }
        }
        if (store_profiles) {
            generator->axis[axis] = profile;
        }
    }
    return 1;
}

static ctraj_real_t initial_polynomial_duration(const ctraj_generator_t* generator,
                                          const ctraj_input_t* input) {
    size_t axis;
    ctraj_real_t duration = ctraj_max(generator->delta_time, input->minimum_duration);
    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_real_t estimate;
        if (!input->enabled[axis]) {
            continue;
        }
        if (input->control_interface == CTRAJ_CONTROL_POSITION) {
            estimate = CTRAJ_REAL(2.0) * ctraj_abs(input->target_position[axis]
                                  - input->current_position[axis])
                     / input->max_velocity[axis];
            duration = ctraj_max(duration, estimate);
        }
        estimate = CTRAJ_REAL(2.0) * ctraj_abs(input->target_velocity[axis]
                              - input->current_velocity[axis])
                 / input->max_acceleration[axis];
        duration = ctraj_max(duration, estimate);
        estimate = CTRAJ_REAL(2.0) * ctraj_abs(input->target_acceleration[axis]
                              - input->current_acceleration[axis])
                 / input->max_jerk[axis];
        duration = ctraj_max(duration, estimate);
    }
    return duration;
}

static ctraj_result_t plan_polynomial(ctraj_generator_t* generator,
                                      const ctraj_input_t* input) {
    ctraj_real_t low = input->minimum_duration;
    ctraj_real_t high = ctraj_min(initial_polynomial_duration(generator, input),
                       generator->config.maximum_duration);
    int iteration;

    if (low > CTRAJ_EPSILON
        && polynomial_duration_is_feasible(generator, input, low, 0)) {
        high = low;
    } else {
        if (high <= low + CTRAJ_EPSILON) {
            high = ctraj_max(generator->delta_time, low * CTRAJ_REAL(1.25) + generator->delta_time);
            if (high > generator->config.maximum_duration) {
                return CTRAJ_ERROR_TRAJECTORY_DURATION;
            }
        }
        for (iteration = 0; iteration < 100; ++iteration) {
            if (polynomial_duration_is_feasible(generator, input, high, 0)) {
                break;
            }
            low = high;
            high *= CTRAJ_REAL(1.5);
            if (!isfinite(high) || high > generator->config.maximum_duration) {
                return CTRAJ_ERROR_TRAJECTORY_DURATION;
            }
        }
        if (iteration == 100) {
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
        }

        for (iteration = 0; iteration < (int)search_iterations(generator); ++iteration) {
            const ctraj_real_t middle = CTRAJ_REAL(0.5) * (low + high);
            if (polynomial_duration_is_feasible(generator, input, middle, 0)) {
                high = middle;
            } else {
                low = middle;
            }
        }
        high *= CTRAJ_REAL(1.0) + CTRAJ_LIMIT_TOLERANCE;
    }

    if (!polynomial_duration_is_feasible(generator, input, high, 1)) {
        return CTRAJ_ERROR_TRAJECTORY_DURATION;
    }
    generator->duration = high;
    return CTRAJ_WORKING;
}

static ctraj_result_t plan_linear_velocity(ctraj_generator_t* generator,
                                           const ctraj_input_t* input) {
    size_t axis;
    ctraj_real_t duration = input->minimum_duration;

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_real_t axis_duration;
        if (!input->enabled[axis]) {
            continue;
        }
        axis_duration = ctraj_abs(input->target_velocity[axis]
                                  - input->current_velocity[axis])
                      / input->max_acceleration[axis];
        duration = ctraj_max(duration, axis_duration);
    }
    if (duration > generator->config.maximum_duration) {
        return CTRAJ_ERROR_TRAJECTORY_DURATION;
    }

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* profile = &generator->axis[axis];
        if (!input->enabled[axis]) {
            continue;
        }
        profile->type = CTRAJ_PROFILE_LINEAR_VELOCITY;
        profile->duration = duration;
        if (duration <= CTRAJ_EPSILON) {
            profile->acceleration = CTRAJ_REAL(0.0);
            profile->target = profile->start;
        } else {
            profile->acceleration = (profile->target_velocity
                                     - profile->start_velocity) / duration;
            profile->target = profile->start
                            + CTRAJ_REAL(0.5)
                              * (profile->start_velocity
                                 + profile->target_velocity) * duration;
        }
    }
    generator->duration = duration;
    return duration <= CTRAJ_EPSILON ? CTRAJ_FINISHED : CTRAJ_WORKING;
}

static int plan_stop_profile(const ctraj_generator_t* generator,
                             const ctraj_input_t* input,
                             size_t axis,
                             ctraj_axis_profile_t* profile) {
    ctraj_real_t duration;
    int iteration;

    fill_axis_boundary(profile, input, axis);
    profile->target_velocity = CTRAJ_REAL(0.0);
    profile->target_acceleration = CTRAJ_REAL(0.0);

    if (nearly_zero(profile->start_velocity)
        && nearly_zero(profile->start_acceleration)) {
        profile->type = CTRAJ_PROFILE_VELOCITY;
        profile->target = profile->start;
        profile->duration = CTRAJ_REAL(0.0);
        return 1;
    }

    duration = generator->delta_time;
    duration = ctraj_max(duration,
                    CTRAJ_REAL(2.0) * ctraj_abs(profile->start_velocity)
                    / input->max_acceleration[axis]);
    duration = ctraj_max(duration,
                    CTRAJ_REAL(2.0) * ctraj_abs(profile->start_acceleration)
                    / input->max_jerk[axis]);

    for (iteration = 0; iteration < 160; ++iteration) {
        ctraj_real_t stop_position;
        ctraj_real_t stop_velocity;
        ctraj_real_t stop_acceleration;
        ctraj_real_t stop_jerk;

        build_velocity_polynomial(profile, duration);
        if (velocity_polynomial_within_limits(profile,
                                              input->max_acceleration[axis],
                                              input->max_jerk[axis],
                                              constraint_samples(generator))
            && velocity_polynomial_within_velocity_limit(
                profile, input->max_velocity[axis])) {
            evaluate_velocity_polynomial(profile, duration,
                                         &stop_position,
                                         &stop_velocity,
                                         &stop_acceleration,
                                         &stop_jerk);
            (void)stop_velocity;
            (void)stop_acceleration;
            (void)stop_jerk;
            profile->target = stop_position;
            return 1;
        }

        duration *= CTRAJ_REAL(1.1);
        if (!isfinite(duration)
            || duration > generator->config.maximum_duration) {
            return 0;
        }
    }
    return 0;
}

static ctraj_result_t plan_stop_then_scurve(ctraj_generator_t* generator,
                                            const ctraj_input_t* input) {
    size_t axis;
    ctraj_real_t stop_phase_duration = CTRAJ_REAL(0.0);
    ctraj_real_t move_phase_duration = CTRAJ_REAL(0.0);

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* stop_profile = &generator->axis[axis];
        memset(&generator->second_axis[axis], 0,
               sizeof(generator->second_axis[axis]));

        if (!input->enabled[axis]) {
            fill_axis_boundary(stop_profile, input, axis);
            stop_profile->type = CTRAJ_PROFILE_CONSTANT_ACCELERATION;
            continue;
        }
        if (!nearly_zero(input->target_velocity[axis])
            || !nearly_zero(input->target_acceleration[axis])) {
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
        }
        if (!plan_stop_profile(generator, input, axis, stop_profile)) {
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
        }
        stop_phase_duration = ctraj_max(stop_phase_duration,
                                   stop_profile->duration);
    }

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* move_profile = &generator->second_axis[axis];
        const ctraj_axis_profile_t* stop_profile = &generator->axis[axis];
        if (!input->enabled[axis]) {
            continue;
        }

        memset(move_profile, 0, sizeof(*move_profile));
        move_profile->start = stop_profile->target;
        move_profile->target = input->target_position[axis];
        move_profile->direction = move_profile->target < move_profile->start
            ? -CTRAJ_REAL(1.0) : CTRAJ_REAL(1.0);
        calculate_fastest_scurve(move_profile,
                                 ctraj_abs(move_profile->target - move_profile->start),
                                 input->max_velocity[axis],
                                 input->max_acceleration[axis],
                                 input->max_jerk[axis]);
        move_phase_duration = ctraj_max(move_phase_duration,
                                   move_profile->duration);
    }

    if (input->minimum_duration > stop_phase_duration) {
        move_phase_duration = ctraj_max(move_phase_duration,
                                   input->minimum_duration - stop_phase_duration);
    }

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        if (input->enabled[axis]) {
            synchronize_scurve(&generator->second_axis[axis],
                               move_phase_duration);
        }
    }

    generator->second_phase_start = stop_phase_duration;
    generator->duration = stop_phase_duration + move_phase_duration;
    generator->multi_phase = 1;
    if (generator->duration > generator->config.maximum_duration) {
        return CTRAJ_ERROR_TRAJECTORY_DURATION;
    }
    return generator->duration <= CTRAJ_EPSILON
        ? CTRAJ_FINISHED : CTRAJ_WORKING;
}

static ctraj_result_t plan_stop_then_trapezoidal(
    ctraj_generator_t* generator,
    const ctraj_input_t* input) {
    size_t axis;
    ctraj_real_t stop_phase_duration = CTRAJ_REAL(0.0);
    ctraj_real_t move_phase_duration = CTRAJ_REAL(0.0);

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* stop_profile = &generator->axis[axis];
        memset(&generator->second_axis[axis], 0,
               sizeof(generator->second_axis[axis]));
        if (!input->enabled[axis]) {
            fill_axis_boundary(stop_profile, input, axis);
            stop_profile->type = CTRAJ_PROFILE_CONSTANT_ACCELERATION;
            continue;
        }
        if (!nearly_zero(input->target_velocity[axis])
            || !nearly_zero(input->target_acceleration[axis])) {
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
        }
        fill_axis_boundary(stop_profile, input, axis);
        stop_phase_duration = ctraj_max(
            stop_phase_duration,
            ctraj_abs(stop_profile->start_velocity)
                / input->max_acceleration[axis]);
    }

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* stop_profile = &generator->axis[axis];
        ctraj_axis_profile_t* move_profile = &generator->second_axis[axis];
        if (!input->enabled[axis]) {
            continue;
        }

        stop_profile->type = CTRAJ_PROFILE_LINEAR_VELOCITY;
        stop_profile->target_velocity = CTRAJ_REAL(0.0);
        stop_profile->target_acceleration = CTRAJ_REAL(0.0);
        stop_profile->duration = stop_phase_duration;
        if (stop_phase_duration <= CTRAJ_EPSILON) {
            stop_profile->acceleration = CTRAJ_REAL(0.0);
            stop_profile->target = stop_profile->start;
        } else {
            stop_profile->acceleration =
                -stop_profile->start_velocity / stop_phase_duration;
            stop_profile->target = stop_profile->start
                                 + CTRAJ_REAL(0.5)
                                   * stop_profile->start_velocity
                                   * stop_phase_duration;
        }

        move_profile->start = stop_profile->target;
        move_profile->target = input->target_position[axis];
        move_profile->direction = move_profile->target < move_profile->start
            ? -CTRAJ_REAL(1.0) : CTRAJ_REAL(1.0);
        calculate_fastest_trapezoidal(
            move_profile,
            ctraj_abs(move_profile->target - move_profile->start),
            input->max_velocity[axis],
            input->max_acceleration[axis]);
        move_phase_duration = ctraj_max(move_phase_duration,
                                        move_profile->duration);
    }

    if (input->minimum_duration > stop_phase_duration) {
        move_phase_duration = ctraj_max(
            move_phase_duration,
            input->minimum_duration - stop_phase_duration);
    }
    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        if (input->enabled[axis]) {
            synchronize_trapezoidal(&generator->second_axis[axis],
                                    move_phase_duration);
        }
    }

    generator->second_phase_start = stop_phase_duration;
    generator->duration = stop_phase_duration + move_phase_duration;
    generator->multi_phase = 1;
    if (generator->duration > generator->config.maximum_duration) {
        return CTRAJ_ERROR_TRAJECTORY_DURATION;
    }
    return generator->duration <= CTRAJ_EPSILON
        ? CTRAJ_FINISHED : CTRAJ_WORKING;
}

static void sample_scurve(const ctraj_axis_profile_t* profile,
                          ctraj_real_t time,
                          ctraj_real_t* position,
                          ctraj_real_t* velocity,
                          ctraj_real_t* acceleration,
                          ctraj_real_t* current_jerk) {
    const ctraj_real_t durations[7] = {
        profile->jerk_time, profile->acceleration_time, profile->jerk_time,
        profile->cruise_time,
        profile->jerk_time, profile->acceleration_time, profile->jerk_time
    };
    const ctraj_real_t jerk_signs[7] = {CTRAJ_REAL(1.0), CTRAJ_REAL(0.0), -CTRAJ_REAL(1.0), CTRAJ_REAL(0.0), -CTRAJ_REAL(1.0), CTRAJ_REAL(0.0), CTRAJ_REAL(1.0)};
    ctraj_real_t remaining = time;
    size_t segment;

    *position = profile->start;
    *velocity = CTRAJ_REAL(0.0);
    *acceleration = CTRAJ_REAL(0.0);
    *current_jerk = CTRAJ_REAL(0.0);

    if (profile->duration <= CTRAJ_EPSILON
        || time >= profile->duration - CTRAJ_EPSILON) {
        *position = profile->target;
        return;
    }

    for (segment = 0; segment < 7; ++segment) {
        const ctraj_real_t segment_jerk =
            profile->direction * jerk_signs[segment] * profile->jerk;
        const ctraj_real_t dt = ctraj_min(remaining, durations[segment]);
        if (dt > CTRAJ_REAL(0.0)) {
            integrate(segment_jerk, dt, position, velocity, acceleration);
            remaining -= dt;
        }
        if (remaining <= CTRAJ_EPSILON) {
            *current_jerk = segment_jerk;
            break;
        }
    }
}

static void sample_trapezoidal(const ctraj_axis_profile_t* profile,
                               ctraj_real_t time,
                               ctraj_real_t* position,
                               ctraj_real_t* velocity,
                               ctraj_real_t* acceleration,
                               ctraj_real_t* jerk) {
    const ctraj_real_t ta = profile->acceleration_time;
    const ctraj_real_t tc = profile->cruise_time;
    const ctraj_real_t signed_acceleration =
        profile->direction * profile->acceleration;
    const ctraj_real_t peak_velocity = signed_acceleration * ta;
    const ctraj_real_t acceleration_distance =
        CTRAJ_REAL(0.5) * signed_acceleration * ta * ta;

    *jerk = CTRAJ_REAL(0.0);
    if (profile->duration <= CTRAJ_EPSILON
        || time >= profile->duration - CTRAJ_EPSILON) {
        *position = profile->target;
        *velocity = CTRAJ_REAL(0.0);
        *acceleration = CTRAJ_REAL(0.0);
    } else if (time < ta) {
        *position = profile->start
                  + CTRAJ_REAL(0.5) * signed_acceleration * time * time;
        *velocity = signed_acceleration * time;
        *acceleration = signed_acceleration;
    } else if (time < ta + tc) {
        const ctraj_real_t cruise_time = time - ta;
        *position = profile->start + acceleration_distance
                  + peak_velocity * cruise_time;
        *velocity = peak_velocity;
        *acceleration = CTRAJ_REAL(0.0);
    } else {
        const ctraj_real_t deceleration_time = time - ta - tc;
        *position = profile->start + acceleration_distance
                  + peak_velocity * tc
                  + peak_velocity * deceleration_time
                  - CTRAJ_REAL(0.5) * signed_acceleration
                    * deceleration_time * deceleration_time;
        *velocity = peak_velocity
                  - signed_acceleration * deceleration_time;
        *acceleration = -signed_acceleration;
    }
}

static void sample_linear_velocity(const ctraj_axis_profile_t* profile,
                                   ctraj_real_t time,
                                   ctraj_real_t* position,
                                   ctraj_real_t* velocity,
                                   ctraj_real_t* acceleration,
                                   ctraj_real_t* jerk) {
    *jerk = CTRAJ_REAL(0.0);
    if (profile->duration <= CTRAJ_EPSILON
        || time >= profile->duration - CTRAJ_EPSILON) {
        *position = profile->target;
        *velocity = profile->target_velocity;
        *acceleration = profile->target_acceleration;
    } else {
        *position = profile->start + profile->start_velocity * time
                  + CTRAJ_REAL(0.5) * profile->acceleration * time * time;
        *velocity = profile->start_velocity + profile->acceleration * time;
        *acceleration = profile->acceleration;
    }
}

static void sample_axis(const ctraj_axis_profile_t* profile,
                        ctraj_real_t time,
                        ctraj_real_t* position,
                        ctraj_real_t* velocity,
                        ctraj_real_t* acceleration,
                        ctraj_real_t* jerk) {
    if (profile->type == CTRAJ_PROFILE_CONSTANT_ACCELERATION) {
        *position = profile->start + profile->start_velocity * time
                  + CTRAJ_REAL(0.5) * profile->start_acceleration * time * time;
        *velocity = profile->start_velocity + profile->start_acceleration * time;
        *acceleration = profile->start_acceleration;
        *jerk = CTRAJ_REAL(0.0);
    } else if (profile->type == CTRAJ_PROFILE_POLYNOMIAL) {
        if (profile->duration <= CTRAJ_EPSILON
            || time >= profile->duration - CTRAJ_EPSILON) {
            *position = profile->target;
            *velocity = profile->target_velocity;
            *acceleration = profile->target_acceleration;
            *jerk = CTRAJ_REAL(0.0);
        } else {
            evaluate_polynomial(profile, time,
                                position, velocity, acceleration, jerk);
        }
    } else if (profile->type == CTRAJ_PROFILE_VELOCITY) {
        if (profile->duration <= CTRAJ_EPSILON) {
            *position = profile->start;
            *velocity = profile->target_velocity;
            *acceleration = profile->target_acceleration;
            *jerk = CTRAJ_REAL(0.0);
        } else {
            evaluate_velocity_polynomial(profile,
                                         ctraj_min(time, profile->duration),
                                         position, velocity, acceleration, jerk);
            if (time >= profile->duration - CTRAJ_EPSILON) {
                *velocity = profile->target_velocity;
                *acceleration = profile->target_acceleration;
                *jerk = CTRAJ_REAL(0.0);
            }
        }
    } else if (profile->type == CTRAJ_PROFILE_TRAPEZOIDAL) {
        sample_trapezoidal(profile, time,
                           position, velocity, acceleration, jerk);
    } else if (profile->type == CTRAJ_PROFILE_LINEAR_VELOCITY) {
        sample_linear_velocity(profile, time,
                               position, velocity, acceleration, jerk);
    } else {
        sample_scurve(profile, time, position, velocity, acceleration, jerk);
    }
}

void ctraj_input_init(ctraj_input_t* input, size_t degrees_of_freedom) {
    size_t axis;
    if (input == NULL) {
        return;
    }
    memset(input, 0, sizeof(*input));
    input->degrees_of_freedom = degrees_of_freedom;
    for (axis = 0; axis < degrees_of_freedom && axis < CTRAJ_MAX_DOF; ++axis) {
        input->enabled[axis] = 1;
    }
}

void ctraj_output_init(ctraj_output_t* output, size_t degrees_of_freedom) {
    if (output == NULL) {
        return;
    }
    memset(output, 0, sizeof(*output));
    output->degrees_of_freedom = degrees_of_freedom;
}

void ctraj_config_init(ctraj_config_t* config) {
    if (config == NULL) {
        return;
    }
    memset(config, 0, sizeof(*config));
    config->mode = CTRAJ_MODE_DESKTOP;
    config->maximum_duration = CTRAJ_DEFAULT_MAX_DURATION;
}

ctraj_result_t ctraj_init(ctraj_generator_t* generator,
                          size_t degrees_of_freedom,
                          ctraj_real_t delta_time) {
    ctraj_config_t config;
    ctraj_config_init(&config);
    return ctraj_init_with_config(generator, degrees_of_freedom,
                                  delta_time, &config);
}

ctraj_result_t ctraj_init_with_config(ctraj_generator_t* generator,
                                      size_t degrees_of_freedom,
                                      ctraj_real_t delta_time,
                                      const ctraj_config_t* config) {
    if (generator == NULL || degrees_of_freedom == 0
        || degrees_of_freedom > CTRAJ_MAX_DOF
        || !isfinite(delta_time) || delta_time <= CTRAJ_REAL(0.0)
        || config == NULL
        || (config->mode != CTRAJ_MODE_DESKTOP
            && config->mode != CTRAJ_MODE_EMBEDDED)
        || (config->constraint_samples > 0U
            && (config->constraint_samples < 8U
                || config->constraint_samples > 1000000U))
        || (config->duration_search_iterations > 0U
            && (config->duration_search_iterations < 8U
                || config->duration_search_iterations > 1000U))
        || !isfinite(config->maximum_duration)
        || config->maximum_duration <= CTRAJ_REAL(0.0)) {
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    memset(generator, 0, sizeof(*generator));
    generator->degrees_of_freedom = degrees_of_freedom;
    generator->delta_time = delta_time;
    generator->config = *config;
    return CTRAJ_FINISHED;
}

ctraj_result_t ctraj_validate_input(const ctraj_generator_t* generator,
                                    const ctraj_input_t* input,
                                    char* error_message,
                                    size_t error_message_capacity) {
    size_t axis;
    if (generator == NULL || input == NULL) {
        set_error(error_message, error_message_capacity, "generator 或 input 为空");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->degrees_of_freedom != generator->degrees_of_freedom) {
        set_error(error_message, error_message_capacity, "输入轴数与规划器轴数不一致");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->control_interface != CTRAJ_CONTROL_POSITION
        && input->control_interface != CTRAJ_CONTROL_VELOCITY) {
        set_error(error_message, error_message_capacity, "control_interface 无效");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->position_profile != CTRAJ_POSITION_PROFILE_S_CURVE
        && input->position_profile != CTRAJ_POSITION_PROFILE_TRAPEZOIDAL) {
        set_error(error_message, error_message_capacity, "position_profile 无效");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->velocity_profile != CTRAJ_VELOCITY_PROFILE_POLYNOMIAL
        && input->velocity_profile != CTRAJ_VELOCITY_PROFILE_LINEAR) {
        set_error(error_message, error_message_capacity, "velocity_profile 无效");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (!isfinite(input->minimum_duration) || input->minimum_duration < CTRAJ_REAL(0.0)) {
        set_error(error_message, error_message_capacity, "minimum_duration 不能为负数");
        return CTRAJ_ERROR_INVALID_INPUT;
    }
    if (input->minimum_duration > generator->config.maximum_duration) {
        set_error(error_message, error_message_capacity,
                  "minimum_duration 超过配置的 maximum_duration");
        return CTRAJ_ERROR_INVALID_INPUT;
    }

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        if (!isfinite(input->current_position[axis])
            || (input->control_interface == CTRAJ_CONTROL_POSITION
                && !isfinite(input->target_position[axis]))
            || !isfinite(input->current_velocity[axis])
            || !isfinite(input->current_acceleration[axis])
            || !isfinite(input->target_velocity[axis])
            || !isfinite(input->target_acceleration[axis])) {
            set_error(error_message, error_message_capacity,
                      "位置、速度或加速度含非有限数值");
            return CTRAJ_ERROR_INVALID_INPUT;
        }
        if (!input->enabled[axis]) {
            continue;
        }
        if ((input->control_interface == CTRAJ_CONTROL_POSITION
             && (!isfinite(input->max_velocity[axis]) || input->max_velocity[axis] <= CTRAJ_REAL(0.0)))
            || !isfinite(input->max_acceleration[axis]) || input->max_acceleration[axis] <= CTRAJ_REAL(0.0)
            || ((input->control_interface == CTRAJ_CONTROL_POSITION
                 || input->velocity_profile == CTRAJ_VELOCITY_PROFILE_POLYNOMIAL)
                && (!isfinite(input->max_jerk[axis])
                    || input->max_jerk[axis] <= CTRAJ_REAL(0.0)))) {
            set_error(error_message, error_message_capacity,
                      "已启用轴所需的运动限制必须为正数");
            return CTRAJ_ERROR_INVALID_INPUT;
        }
        if ((input->control_interface == CTRAJ_CONTROL_POSITION
             && (ctraj_abs(input->current_velocity[axis]) > input->max_velocity[axis] + CTRAJ_EPSILON
                 || ctraj_abs(input->target_velocity[axis]) > input->max_velocity[axis] + CTRAJ_EPSILON))
            || ctraj_abs(input->current_acceleration[axis]) > input->max_acceleration[axis] + CTRAJ_EPSILON
            || ctraj_abs(input->target_acceleration[axis]) > input->max_acceleration[axis] + CTRAJ_EPSILON) {
            set_error(error_message, error_message_capacity,
                      "当前或目标速度、加速度超过对应限制");
            return CTRAJ_ERROR_INVALID_INPUT;
        }
    }

    set_error(error_message, error_message_capacity, "");
    return CTRAJ_FINISHED;
}

ctraj_result_t ctraj_plan(ctraj_generator_t* generator,
                          const ctraj_input_t* input) {
    size_t axis;
    int all_enabled_axes_at_rest = 1;
    int all_enabled_targets_at_rest = 1;
    int has_state_change = 0;
    ctraj_result_t result;

    result = ctraj_validate_input(generator, input, NULL, 0);
    if (result < 0) {
        return result;
    }

    generator->duration = CTRAJ_REAL(0.0);
    generator->time = CTRAJ_REAL(0.0);
    generator->update_count = 0UL;
    generator->planned = 0;
    generator->multi_phase = 0;
    generator->second_phase_start = CTRAJ_REAL(0.0);

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        ctraj_axis_profile_t* profile = &generator->axis[axis];
        fill_axis_boundary(profile, input, axis);
        if (!input->enabled[axis]) {
            profile->type = CTRAJ_PROFILE_CONSTANT_ACCELERATION;
            continue;
        }
        if (input->control_interface == CTRAJ_CONTROL_VELOCITY) {
            if (values_differ(profile->start_velocity, profile->target_velocity, CTRAJ_EPSILON)
                || values_differ(profile->start_acceleration, profile->target_acceleration, CTRAJ_EPSILON)) {
                has_state_change = 1;
            }
        } else {
            if (!nearly_zero(profile->start_velocity)
                || !nearly_zero(profile->start_acceleration)
                || !nearly_zero(profile->target_velocity)
                || !nearly_zero(profile->target_acceleration)) {
                all_enabled_axes_at_rest = 0;
            }
            if (!nearly_zero(profile->target_velocity)
                || !nearly_zero(profile->target_acceleration)) {
                all_enabled_targets_at_rest = 0;
            }
            if (values_differ(profile->start, profile->target, CTRAJ_EPSILON)
                || values_differ(profile->start_velocity, profile->target_velocity, CTRAJ_EPSILON)
                || values_differ(profile->start_acceleration, profile->target_acceleration, CTRAJ_EPSILON)) {
                has_state_change = 1;
            }
        }
    }

    if (input->control_interface == CTRAJ_CONTROL_VELOCITY) {
        if (!has_state_change && input->minimum_duration <= CTRAJ_EPSILON) {
            generator->duration = CTRAJ_REAL(0.0);
            for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
                if (input->enabled[axis]) {
                    generator->axis[axis].type = input->velocity_profile
                        == CTRAJ_VELOCITY_PROFILE_LINEAR
                        ? CTRAJ_PROFILE_LINEAR_VELOCITY
                        : CTRAJ_PROFILE_VELOCITY;
                }
            }
        } else if (input->velocity_profile
                   == CTRAJ_VELOCITY_PROFILE_LINEAR) {
            result = plan_linear_velocity(generator, input);
            if (result < 0) {
                return result;
            }
        } else {
            result = plan_polynomial(generator, input);
            if (result < 0) {
                return result;
            }
        }
    } else if (!has_state_change && input->minimum_duration <= CTRAJ_EPSILON) {
        generator->duration = CTRAJ_REAL(0.0);
        for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
            if (input->enabled[axis]) {
                generator->axis[axis].type = all_enabled_axes_at_rest
                    ? CTRAJ_PROFILE_SCURVE : CTRAJ_PROFILE_POLYNOMIAL;
            }
        }
    } else if (all_enabled_axes_at_rest) {
        generator->duration = input->minimum_duration;
        for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
            ctraj_axis_profile_t* profile = &generator->axis[axis];
            if (!input->enabled[axis]) {
                continue;
            }
            if (input->position_profile
                == CTRAJ_POSITION_PROFILE_TRAPEZOIDAL) {
                calculate_fastest_trapezoidal(
                    profile,
                    ctraj_abs(profile->target - profile->start),
                    input->max_velocity[axis],
                    input->max_acceleration[axis]);
            } else {
                calculate_fastest_scurve(
                    profile,
                    ctraj_abs(profile->target - profile->start),
                    input->max_velocity[axis],
                    input->max_acceleration[axis],
                    input->max_jerk[axis]);
            }
            generator->duration = ctraj_max(generator->duration, profile->duration);
        }
        for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
            if (input->enabled[axis]) {
                if (input->position_profile
                    == CTRAJ_POSITION_PROFILE_TRAPEZOIDAL) {
                    synchronize_trapezoidal(&generator->axis[axis],
                                            generator->duration);
                } else {
                    synchronize_scurve(&generator->axis[axis],
                                       generator->duration);
                }
            }
        }
        if (generator->duration > generator->config.maximum_duration) {
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
        }
    } else if (input->position_profile
                   == CTRAJ_POSITION_PROFILE_TRAPEZOIDAL
               && all_enabled_targets_at_rest) {
        result = plan_stop_then_trapezoidal(generator, input);
        if (result < 0) {
            return result;
        }
    } else {
        result = plan_polynomial(generator, input);
        if (result == CTRAJ_ERROR_TRAJECTORY_DURATION) {
            result = plan_stop_then_scurve(generator, input);
        }
        if (result < 0) {
            return result;
        }
    }

    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        if (!input->enabled[axis]) {
            generator->axis[axis].duration = generator->duration;
        }
    }
    generator->planned_input = *input;
    generator->planned = 1;
    return generator->duration <= CTRAJ_EPSILON ? CTRAJ_FINISHED : CTRAJ_WORKING;
}

ctraj_result_t ctraj_sample(const ctraj_generator_t* generator,
                            ctraj_real_t time,
                            ctraj_output_t* output) {
    size_t axis;
    ctraj_real_t clamped_time;
    if (generator == NULL || output == NULL || !generator->planned) {
        return CTRAJ_ERROR_NOT_PLANNED;
    }
    if (!isfinite(time) || time < CTRAJ_REAL(0.0)) {
        return CTRAJ_ERROR_INVALID_INPUT;
    }

    clamped_time = ctraj_min(time, generator->duration);
    ctraj_output_init(output, generator->degrees_of_freedom);
    output->time = clamped_time;
    output->duration = generator->duration;
    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        const ctraj_axis_profile_t* profile = &generator->axis[axis];
        ctraj_real_t profile_time = clamped_time;

        if (generator->multi_phase
            && generator->planned_input.enabled[axis]
            && clamped_time >= generator->second_phase_start) {
            profile = &generator->second_axis[axis];
            profile_time = clamped_time - generator->second_phase_start;
        }
        sample_axis(profile, profile_time,
                    &output->new_position[axis],
                    &output->new_velocity[axis],
                    &output->new_acceleration[axis],
                    &output->new_jerk[axis]);
    }
    return clamped_time >= generator->duration - CTRAJ_EPSILON
        ? CTRAJ_FINISHED : CTRAJ_WORKING;
}

ctraj_result_t ctraj_update(ctraj_generator_t* generator,
                            ctraj_output_t* output) {
    if (generator == NULL || !generator->planned) {
        return CTRAJ_ERROR_NOT_PLANNED;
    }
    ++generator->update_count;
    generator->time = ctraj_min((ctraj_real_t)generator->update_count
                                * generator->delta_time,
                                generator->duration);
    return ctraj_sample(generator, generator->time, output);
}

static int input_requires_replan(const ctraj_generator_t* generator,
                                 const ctraj_input_t* input) {
    size_t axis;
    ctraj_output_t expected;
    const ctraj_input_t* previous = &generator->planned_input;

    if (!generator->planned
        || input->degrees_of_freedom != previous->degrees_of_freedom
        || input->control_interface != previous->control_interface
        || (input->control_interface == CTRAJ_CONTROL_VELOCITY
            && input->velocity_profile != previous->velocity_profile)
        || values_differ(input->minimum_duration, previous->minimum_duration,
                         CTRAJ_EPSILON)) {
        return 1;
    }
    if (ctraj_sample(generator, generator->time, &expected) < 0) {
        return 1;
    }
    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        if (input->enabled[axis] != previous->enabled[axis]
            || values_differ(input->target_velocity[axis], previous->target_velocity[axis], CTRAJ_EPSILON)
            || values_differ(input->target_acceleration[axis], previous->target_acceleration[axis], CTRAJ_EPSILON)
            || values_differ(input->max_acceleration[axis], previous->max_acceleration[axis], CTRAJ_EPSILON)
            || ((input->control_interface == CTRAJ_CONTROL_POSITION
                 || input->velocity_profile == CTRAJ_VELOCITY_PROFILE_POLYNOMIAL)
                && values_differ(input->max_jerk[axis], previous->max_jerk[axis], CTRAJ_EPSILON))
            || values_differ(input->current_velocity[axis], expected.new_velocity[axis], CTRAJ_STATE_TOLERANCE)
            || values_differ(input->current_acceleration[axis], expected.new_acceleration[axis], CTRAJ_STATE_TOLERANCE)) {
            return 1;
        }
        if (input->control_interface == CTRAJ_CONTROL_POSITION
            && (input->position_profile != previous->position_profile
                || values_differ(input->target_position[axis], previous->target_position[axis], CTRAJ_EPSILON)
                || values_differ(input->max_velocity[axis], previous->max_velocity[axis], CTRAJ_EPSILON)
                || values_differ(input->current_position[axis], expected.new_position[axis], CTRAJ_STATE_TOLERANCE))) {
            return 1;
        }
    }
    return 0;
}

ctraj_result_t ctraj_update_online(ctraj_generator_t* generator,
                                   const ctraj_input_t* input,
                                   ctraj_output_t* output) {
    int new_calculation;
    ctraj_result_t result;
    if (generator == NULL || input == NULL || output == NULL) {
        return CTRAJ_ERROR_INVALID_INPUT;
    }

    new_calculation = input_requires_replan(generator, input);
    if (new_calculation) {
        result = ctraj_plan(generator, input);
        if (result < 0) {
            return result;
        }
    }
    result = ctraj_update(generator, output);
    output->new_calculation = new_calculation;
    return result;
}

void ctraj_pass_output_to_input(const ctraj_output_t* output,
                                ctraj_input_t* input) {
    size_t axis;
    size_t count;
    if (output == NULL || input == NULL) {
        return;
    }
    count = output->degrees_of_freedom < input->degrees_of_freedom
        ? output->degrees_of_freedom : input->degrees_of_freedom;
    for (axis = 0; axis < count; ++axis) {
        input->current_position[axis] = output->new_position[axis];
        input->current_velocity[axis] = output->new_velocity[axis];
        input->current_acceleration[axis] = output->new_acceleration[axis];
    }
}

ctraj_real_t ctraj_get_duration(const ctraj_generator_t* generator) {
    return generator != NULL && generator->planned ? generator->duration : CTRAJ_REAL(0.0);
}

const char* ctraj_result_string(ctraj_result_t result) {
    switch (result) {
        case CTRAJ_ERROR_INVALID_INPUT: return "invalid input";
        case CTRAJ_ERROR_TRAJECTORY_DURATION: return "trajectory duration error";
        case CTRAJ_ERROR_UNSUPPORTED: return "unsupported in this numeric backend";
        case CTRAJ_ERROR_NOT_PLANNED: return "trajectory not planned";
        case CTRAJ_ERROR: return "error";
        case CTRAJ_WORKING: return "working";
        case CTRAJ_FINISHED: return "finished";
        default: return "unknown result";
    }
}
#endif
