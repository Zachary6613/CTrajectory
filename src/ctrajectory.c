#include "ctrajectory/ctrajectory.h"

#include <math.h>
#include <string.h>

#define CTRAJ_EPSILON 1e-12
#define CTRAJ_STATE_TOLERANCE 1e-8
#define CTRAJ_DESKTOP_LIMIT_SAMPLES 1024U
#define CTRAJ_EMBEDDED_LIMIT_SAMPLES 128U
#define CTRAJ_DESKTOP_SEARCH_ITERATIONS 60U
#define CTRAJ_EMBEDDED_SEARCH_ITERATIONS 24U
#define CTRAJ_DEFAULT_MAX_DURATION 1000000.0

#define CTRAJ_PROFILE_SCURVE 1
#define CTRAJ_PROFILE_POLYNOMIAL 2
#define CTRAJ_PROFILE_CONSTANT_ACCELERATION 3
#define CTRAJ_PROFILE_VELOCITY 4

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

static int nearly_zero(double value) {
    return fabs(value) <= CTRAJ_EPSILON;
}

static int values_differ(double lhs, double rhs, double tolerance) {
    const double scale = fmax(1.0, fmax(fabs(lhs), fabs(rhs)));
    return fabs(lhs - rhs) > tolerance * scale;
}

static void integrate(double jerk,
                      double dt,
                      double* position,
                      double* velocity,
                      double* acceleration) {
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    *position += *velocity * dt + 0.5 * *acceleration * dt2 + jerk * dt3 / 6.0;
    *velocity += *acceleration * dt + 0.5 * jerk * dt2;
    *acceleration += jerk * dt;
}

static void calculate_fastest_scurve(ctraj_axis_profile_t* profile,
                                     double distance,
                                     double max_velocity,
                                     double max_acceleration,
                                     double max_jerk) {
    double tj_velocity;
    double ta_velocity;
    double distance_to_velocity;
    const double tj_acceleration = max_acceleration / max_jerk;
    const double velocity_at_acceleration = max_acceleration * tj_acceleration;

    profile->type = CTRAJ_PROFILE_SCURVE;
    if (distance <= CTRAJ_EPSILON) {
        profile->jerk = 0.0;
        profile->duration = 0.0;
        return;
    }

    if (max_velocity >= velocity_at_acceleration) {
        tj_velocity = tj_acceleration;
        ta_velocity = max_velocity / max_acceleration - tj_velocity;
    } else {
        tj_velocity = sqrt(max_velocity / max_jerk);
        ta_velocity = 0.0;
    }

    distance_to_velocity = max_velocity * (2.0 * tj_velocity + ta_velocity);
    profile->jerk = max_jerk;

    if (distance >= distance_to_velocity - CTRAJ_EPSILON) {
        profile->jerk_time = tj_velocity;
        profile->acceleration_time = ta_velocity;
        profile->cruise_time = fmax(0.0,
                                    (distance - distance_to_velocity) / max_velocity);
    } else {
        const double distance_to_acceleration =
            2.0 * max_acceleration * tj_acceleration * tj_acceleration;

        if (distance < distance_to_acceleration) {
            profile->jerk_time = cbrt(distance / (2.0 * max_jerk));
            profile->acceleration_time = 0.0;
        } else {
            profile->jerk_time = tj_acceleration;
            profile->acceleration_time =
                0.5 * (-3.0 * tj_acceleration
                       + sqrt(tj_acceleration * tj_acceleration
                              + 4.0 * distance / max_acceleration));
        }
    }

    profile->duration = 4.0 * profile->jerk_time
                      + 2.0 * profile->acceleration_time
                      + profile->cruise_time;
}

static void synchronize_scurve(ctraj_axis_profile_t* profile, double duration) {
    double scale;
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

static void build_polynomial(ctraj_axis_profile_t* profile,
                             double duration) {
    double* c = profile->coefficient;
    double delta_position;
    double delta_velocity;
    double delta_acceleration;

    profile->type = CTRAJ_PROFILE_POLYNOMIAL;
    profile->duration = duration;
    c[0] = profile->start;
    c[1] = profile->start_velocity * duration;
    c[2] = 0.5 * profile->start_acceleration * duration * duration;

    delta_position = profile->target - c[0] - c[1] - c[2];
    delta_velocity = profile->target_velocity * duration - c[1] - 2.0 * c[2];
    delta_acceleration =
        profile->target_acceleration * duration * duration - 2.0 * c[2];

    c[3] = 10.0 * delta_position - 4.0 * delta_velocity
         + 0.5 * delta_acceleration;
    c[4] = -15.0 * delta_position + 7.0 * delta_velocity
         - delta_acceleration;
    c[5] = 6.0 * delta_position - 3.0 * delta_velocity
         + 0.5 * delta_acceleration;
}

static void evaluate_polynomial(const ctraj_axis_profile_t* profile,
                                double time,
                                double* position,
                                double* velocity,
                                double* acceleration,
                                double* jerk) {
    const double duration = profile->duration;
    const double s = time / duration;
    const double* c = profile->coefficient;

    *position = c[0] + s * (c[1] + s * (c[2] + s * (c[3]
              + s * (c[4] + s * c[5]))));
    *velocity = (c[1] + s * (2.0 * c[2] + s * (3.0 * c[3]
              + s * (4.0 * c[4] + s * 5.0 * c[5])))) / duration;
    *acceleration = (2.0 * c[2] + s * (6.0 * c[3]
                  + s * (12.0 * c[4] + s * 20.0 * c[5])))
                  / (duration * duration);
    *jerk = (6.0 * c[3] + s * (24.0 * c[4] + s * 60.0 * c[5]))
          / (duration * duration * duration);
}

static void build_velocity_polynomial(ctraj_axis_profile_t* profile,
                                      double duration) {
    double* c = profile->coefficient;
    double delta_velocity;
    double delta_acceleration;

    profile->type = CTRAJ_PROFILE_VELOCITY;
    profile->duration = duration;
    c[0] = profile->start_velocity;
    c[1] = profile->start_acceleration * duration;
    delta_velocity = profile->target_velocity - c[0] - c[1];
    delta_acceleration = profile->target_acceleration * duration - c[1];
    c[2] = 3.0 * delta_velocity - delta_acceleration;
    c[3] = delta_acceleration - 2.0 * delta_velocity;
    c[4] = 0.0;
    c[5] = 0.0;
}

static void evaluate_velocity_polynomial(const ctraj_axis_profile_t* profile,
                                         double time,
                                         double* position,
                                         double* velocity,
                                         double* acceleration,
                                         double* jerk) {
    const double duration = profile->duration;
    const double s = time / duration;
    const double s2 = s * s;
    const double s3 = s2 * s;
    const double* c = profile->coefficient;

    *position = profile->start + duration
              * (c[0] * s + 0.5 * c[1] * s2
                 + c[2] * s3 / 3.0 + 0.25 * c[3] * s3 * s);
    *velocity = c[0] + c[1] * s + c[2] * s2 + c[3] * s3;
    *acceleration = (c[1] + 2.0 * c[2] * s + 3.0 * c[3] * s2)
                  / duration;
    *jerk = (2.0 * c[2] + 6.0 * c[3] * s) / (duration * duration);
}

static int polynomial_within_limits(const ctraj_axis_profile_t* profile,
                                    double max_velocity,
                                    double max_acceleration,
                                    double max_jerk,
                                    unsigned int sample_count) {
    unsigned int sample;
    const double velocity_limit = max_velocity * (1.0 + 1e-10) + 1e-12;
    const double acceleration_limit = max_acceleration * (1.0 + 1e-10) + 1e-12;
    const double jerk_limit = max_jerk * (1.0 + 1e-10) + 1e-12;

    for (sample = 0; sample <= sample_count; ++sample) {
        double position;
        double velocity;
        double acceleration;
        double jerk;
        const double time = profile->duration
                          * (double)sample / (double)sample_count;
        evaluate_polynomial(profile, time,
                            &position, &velocity, &acceleration, &jerk);
        (void)position;
        if (fabs(velocity) > velocity_limit
            || fabs(acceleration) > acceleration_limit
            || fabs(jerk) > jerk_limit) {
            return 0;
        }
    }
    return 1;
}

static int velocity_polynomial_within_limits(const ctraj_axis_profile_t* profile,
                                             double max_acceleration,
                                             double max_jerk,
                                             unsigned int sample_count) {
    const double* c = profile->coefficient;
    const double duration = profile->duration;
    const double duration2 = duration * duration;
    const double acceleration_limit = max_acceleration * (1.0 + 1e-10) + 1e-12;
    const double jerk_limit = max_jerk * (1.0 + 1e-10) + 1e-12;
    const double acceleration_start = c[1] / duration;
    const double acceleration_end = (c[1] + 2.0 * c[2] + 3.0 * c[3])
                                  / duration;
    const double jerk_start = 2.0 * c[2] / duration2;
    const double jerk_end = (2.0 * c[2] + 6.0 * c[3]) / duration2;
    double acceleration_extreme = 0.0;
    double extreme_s = -1.0;

    (void)sample_count;
    if (fabs(c[3]) > CTRAJ_EPSILON) {
        extreme_s = -c[2] / (3.0 * c[3]);
    }
    if (extreme_s > 0.0 && extreme_s < 1.0) {
        acceleration_extreme =
            (c[1] + 2.0 * c[2] * extreme_s
             + 3.0 * c[3] * extreme_s * extreme_s) / duration;
    }

    return fabs(acceleration_start) <= acceleration_limit
        && fabs(acceleration_end) <= acceleration_limit
        && (extreme_s <= 0.0 || extreme_s >= 1.0
            || fabs(acceleration_extreme) <= acceleration_limit)
        && fabs(jerk_start) <= jerk_limit
        && fabs(jerk_end) <= jerk_limit;
}

static double velocity_polynomial_at_s(const ctraj_axis_profile_t* profile,
                                       double s) {
    const double* c = profile->coefficient;
    return c[0] + s * (c[1] + s * (c[2] + s * c[3]));
}

static int velocity_polynomial_within_velocity_limit(
    const ctraj_axis_profile_t* profile,
    double max_velocity) {
    const double* c = profile->coefficient;
    const double limit = max_velocity * (1.0 + 1e-10) + 1e-12;
    const double quadratic = 3.0 * c[3];
    const double linear = 2.0 * c[2];
    const double constant = c[1];
    double roots[2];
    size_t root_count = 0;
    size_t index;

    if (fabs(velocity_polynomial_at_s(profile, 0.0)) > limit
        || fabs(velocity_polynomial_at_s(profile, 1.0)) > limit) {
        return 0;
    }

    if (fabs(quadratic) <= CTRAJ_EPSILON) {
        if (fabs(linear) > CTRAJ_EPSILON) {
            roots[root_count++] = -constant / linear;
        }
    } else {
        const double discriminant = linear * linear
                                  - 4.0 * quadratic * constant;
        if (discriminant >= 0.0) {
            const double square_root = sqrt(discriminant);
            roots[root_count++] = (-linear - square_root) / (2.0 * quadratic);
            roots[root_count++] = (-linear + square_root) / (2.0 * quadratic);
        }
    }

    for (index = 0; index < root_count; ++index) {
        if (roots[index] > 0.0 && roots[index] < 1.0
            && fabs(velocity_polynomial_at_s(profile, roots[index])) > limit) {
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
    profile->direction = profile->target < profile->start ? -1.0 : 1.0;
}

static int polynomial_duration_is_feasible(ctraj_generator_t* generator,
                                           const ctraj_input_t* input,
                                           double duration,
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

static double initial_polynomial_duration(const ctraj_generator_t* generator,
                                          const ctraj_input_t* input) {
    size_t axis;
    double duration = fmax(generator->delta_time, input->minimum_duration);
    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        double estimate;
        if (!input->enabled[axis]) {
            continue;
        }
        if (input->control_interface == CTRAJ_CONTROL_POSITION) {
            estimate = 2.0 * fabs(input->target_position[axis]
                                  - input->current_position[axis])
                     / input->max_velocity[axis];
            duration = fmax(duration, estimate);
        }
        estimate = 2.0 * fabs(input->target_velocity[axis]
                              - input->current_velocity[axis])
                 / input->max_acceleration[axis];
        duration = fmax(duration, estimate);
        estimate = 2.0 * fabs(input->target_acceleration[axis]
                              - input->current_acceleration[axis])
                 / input->max_jerk[axis];
        duration = fmax(duration, estimate);
    }
    return duration;
}

static ctraj_result_t plan_polynomial(ctraj_generator_t* generator,
                                      const ctraj_input_t* input) {
    double low = input->minimum_duration;
    double high = fmin(initial_polynomial_duration(generator, input),
                       generator->config.maximum_duration);
    int iteration;

    if (low > CTRAJ_EPSILON
        && polynomial_duration_is_feasible(generator, input, low, 0)) {
        high = low;
    } else {
        if (high <= low + CTRAJ_EPSILON) {
            high = fmax(generator->delta_time, low * 1.25 + generator->delta_time);
            if (high > generator->config.maximum_duration) {
                return CTRAJ_ERROR_TRAJECTORY_DURATION;
            }
        }
        for (iteration = 0; iteration < 100; ++iteration) {
            if (polynomial_duration_is_feasible(generator, input, high, 0)) {
                break;
            }
            low = high;
            high *= 1.5;
            if (!isfinite(high) || high > generator->config.maximum_duration) {
                return CTRAJ_ERROR_TRAJECTORY_DURATION;
            }
        }
        if (iteration == 100) {
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
        }

        for (iteration = 0; iteration < (int)search_iterations(generator); ++iteration) {
            const double middle = 0.5 * (low + high);
            if (polynomial_duration_is_feasible(generator, input, middle, 0)) {
                high = middle;
            } else {
                low = middle;
            }
        }
        high *= 1.0 + 1e-9;
    }

    if (!polynomial_duration_is_feasible(generator, input, high, 1)) {
        return CTRAJ_ERROR_TRAJECTORY_DURATION;
    }
    generator->duration = high;
    return CTRAJ_WORKING;
}

static int plan_stop_profile(const ctraj_generator_t* generator,
                             const ctraj_input_t* input,
                             size_t axis,
                             ctraj_axis_profile_t* profile) {
    double duration;
    int iteration;

    fill_axis_boundary(profile, input, axis);
    profile->target_velocity = 0.0;
    profile->target_acceleration = 0.0;

    if (nearly_zero(profile->start_velocity)
        && nearly_zero(profile->start_acceleration)) {
        profile->type = CTRAJ_PROFILE_VELOCITY;
        profile->target = profile->start;
        profile->duration = 0.0;
        return 1;
    }

    duration = generator->delta_time;
    duration = fmax(duration,
                    2.0 * fabs(profile->start_velocity)
                    / input->max_acceleration[axis]);
    duration = fmax(duration,
                    2.0 * fabs(profile->start_acceleration)
                    / input->max_jerk[axis]);

    for (iteration = 0; iteration < 160; ++iteration) {
        double stop_position;
        double stop_velocity;
        double stop_acceleration;
        double stop_jerk;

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

        duration *= 1.1;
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
    double stop_phase_duration = 0.0;
    double move_phase_duration = 0.0;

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
        stop_phase_duration = fmax(stop_phase_duration,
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
            ? -1.0 : 1.0;
        calculate_fastest_scurve(move_profile,
                                 fabs(move_profile->target - move_profile->start),
                                 input->max_velocity[axis],
                                 input->max_acceleration[axis],
                                 input->max_jerk[axis]);
        move_phase_duration = fmax(move_phase_duration,
                                   move_profile->duration);
    }

    if (input->minimum_duration > stop_phase_duration) {
        move_phase_duration = fmax(move_phase_duration,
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

static void sample_scurve(const ctraj_axis_profile_t* profile,
                          double time,
                          double* position,
                          double* velocity,
                          double* acceleration,
                          double* current_jerk) {
    const double durations[7] = {
        profile->jerk_time, profile->acceleration_time, profile->jerk_time,
        profile->cruise_time,
        profile->jerk_time, profile->acceleration_time, profile->jerk_time
    };
    const double jerk_signs[7] = {1.0, 0.0, -1.0, 0.0, -1.0, 0.0, 1.0};
    double remaining = time;
    size_t segment;

    *position = profile->start;
    *velocity = 0.0;
    *acceleration = 0.0;
    *current_jerk = 0.0;

    if (profile->duration <= CTRAJ_EPSILON
        || time >= profile->duration - CTRAJ_EPSILON) {
        *position = profile->target;
        return;
    }

    for (segment = 0; segment < 7; ++segment) {
        const double segment_jerk =
            profile->direction * jerk_signs[segment] * profile->jerk;
        const double dt = fmin(remaining, durations[segment]);
        if (dt > 0.0) {
            integrate(segment_jerk, dt, position, velocity, acceleration);
            remaining -= dt;
        }
        if (remaining <= CTRAJ_EPSILON) {
            *current_jerk = segment_jerk;
            break;
        }
    }
}

static void sample_axis(const ctraj_axis_profile_t* profile,
                        double time,
                        double* position,
                        double* velocity,
                        double* acceleration,
                        double* jerk) {
    if (profile->type == CTRAJ_PROFILE_CONSTANT_ACCELERATION) {
        *position = profile->start + profile->start_velocity * time
                  + 0.5 * profile->start_acceleration * time * time;
        *velocity = profile->start_velocity + profile->start_acceleration * time;
        *acceleration = profile->start_acceleration;
        *jerk = 0.0;
    } else if (profile->type == CTRAJ_PROFILE_POLYNOMIAL) {
        if (profile->duration <= CTRAJ_EPSILON
            || time >= profile->duration - CTRAJ_EPSILON) {
            *position = profile->target;
            *velocity = profile->target_velocity;
            *acceleration = profile->target_acceleration;
            *jerk = 0.0;
        } else {
            evaluate_polynomial(profile, time,
                                position, velocity, acceleration, jerk);
        }
    } else if (profile->type == CTRAJ_PROFILE_VELOCITY) {
        if (profile->duration <= CTRAJ_EPSILON) {
            *position = profile->start;
            *velocity = profile->target_velocity;
            *acceleration = profile->target_acceleration;
            *jerk = 0.0;
        } else {
            evaluate_velocity_polynomial(profile,
                                         fmin(time, profile->duration),
                                         position, velocity, acceleration, jerk);
            if (time >= profile->duration - CTRAJ_EPSILON) {
                *velocity = profile->target_velocity;
                *acceleration = profile->target_acceleration;
                *jerk = 0.0;
            }
        }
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
                          double delta_time) {
    ctraj_config_t config;
    ctraj_config_init(&config);
    return ctraj_init_with_config(generator, degrees_of_freedom,
                                  delta_time, &config);
}

ctraj_result_t ctraj_init_with_config(ctraj_generator_t* generator,
                                      size_t degrees_of_freedom,
                                      double delta_time,
                                      const ctraj_config_t* config) {
    if (generator == NULL || degrees_of_freedom == 0
        || degrees_of_freedom > CTRAJ_MAX_DOF
        || !isfinite(delta_time) || delta_time <= 0.0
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
        || config->maximum_duration <= 0.0) {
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
    if (!isfinite(input->minimum_duration) || input->minimum_duration < 0.0) {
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
             && (!isfinite(input->max_velocity[axis]) || input->max_velocity[axis] <= 0.0))
            || !isfinite(input->max_acceleration[axis]) || input->max_acceleration[axis] <= 0.0
            || !isfinite(input->max_jerk[axis]) || input->max_jerk[axis] <= 0.0) {
            set_error(error_message, error_message_capacity,
                      "已启用轴所需的运动限制必须为正数");
            return CTRAJ_ERROR_INVALID_INPUT;
        }
        if ((input->control_interface == CTRAJ_CONTROL_POSITION
             && (fabs(input->current_velocity[axis]) > input->max_velocity[axis] + CTRAJ_EPSILON
                 || fabs(input->target_velocity[axis]) > input->max_velocity[axis] + CTRAJ_EPSILON))
            || fabs(input->current_acceleration[axis]) > input->max_acceleration[axis] + CTRAJ_EPSILON
            || fabs(input->target_acceleration[axis]) > input->max_acceleration[axis] + CTRAJ_EPSILON) {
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
    int has_state_change = 0;
    ctraj_result_t result;

    result = ctraj_validate_input(generator, input, NULL, 0);
    if (result < 0) {
        return result;
    }

    generator->duration = 0.0;
    generator->time = 0.0;
    generator->planned = 0;
    generator->multi_phase = 0;
    generator->second_phase_start = 0.0;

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
            if (values_differ(profile->start, profile->target, CTRAJ_EPSILON)
                || values_differ(profile->start_velocity, profile->target_velocity, CTRAJ_EPSILON)
                || values_differ(profile->start_acceleration, profile->target_acceleration, CTRAJ_EPSILON)) {
                has_state_change = 1;
            }
        }
    }

    if (input->control_interface == CTRAJ_CONTROL_VELOCITY) {
        if (!has_state_change && input->minimum_duration <= CTRAJ_EPSILON) {
            generator->duration = 0.0;
            for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
                if (input->enabled[axis]) {
                    generator->axis[axis].type = CTRAJ_PROFILE_VELOCITY;
                }
            }
        } else {
            result = plan_polynomial(generator, input);
            if (result < 0) {
                return result;
            }
        }
    } else if (!has_state_change && input->minimum_duration <= CTRAJ_EPSILON) {
        generator->duration = 0.0;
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
            calculate_fastest_scurve(profile,
                                     fabs(profile->target - profile->start),
                                     input->max_velocity[axis],
                                     input->max_acceleration[axis],
                                     input->max_jerk[axis]);
            generator->duration = fmax(generator->duration, profile->duration);
        }
        for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
            if (input->enabled[axis]) {
                synchronize_scurve(&generator->axis[axis], generator->duration);
            }
        }
        if (generator->duration > generator->config.maximum_duration) {
            return CTRAJ_ERROR_TRAJECTORY_DURATION;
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
                            double time,
                            ctraj_output_t* output) {
    size_t axis;
    double clamped_time;
    if (generator == NULL || output == NULL || !generator->planned) {
        return CTRAJ_ERROR_NOT_PLANNED;
    }
    if (!isfinite(time) || time < 0.0) {
        return CTRAJ_ERROR_INVALID_INPUT;
    }

    clamped_time = fmin(time, generator->duration);
    ctraj_output_init(output, generator->degrees_of_freedom);
    output->time = clamped_time;
    output->duration = generator->duration;
    for (axis = 0; axis < generator->degrees_of_freedom; ++axis) {
        const ctraj_axis_profile_t* profile = &generator->axis[axis];
        double profile_time = clamped_time;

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
    generator->time = fmin(generator->time + generator->delta_time,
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
            || values_differ(input->max_jerk[axis], previous->max_jerk[axis], CTRAJ_EPSILON)
            || values_differ(input->current_velocity[axis], expected.new_velocity[axis], CTRAJ_STATE_TOLERANCE)
            || values_differ(input->current_acceleration[axis], expected.new_acceleration[axis], CTRAJ_STATE_TOLERANCE)) {
            return 1;
        }
        if (input->control_interface == CTRAJ_CONTROL_POSITION
            && (values_differ(input->target_position[axis], previous->target_position[axis], CTRAJ_EPSILON)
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

double ctraj_get_duration(const ctraj_generator_t* generator) {
    return generator != NULL && generator->planned ? generator->duration : 0.0;
}

const char* ctraj_result_string(ctraj_result_t result) {
    switch (result) {
        case CTRAJ_ERROR_INVALID_INPUT: return "invalid input";
        case CTRAJ_ERROR_TRAJECTORY_DURATION: return "trajectory duration error";
        case CTRAJ_ERROR_NOT_PLANNED: return "trajectory not planned";
        case CTRAJ_ERROR: return "error";
        case CTRAJ_WORKING: return "working";
        case CTRAJ_FINISHED: return "finished";
        default: return "unknown result";
    }
}
