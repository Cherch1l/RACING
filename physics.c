#include "race.h"

#include <math.h>
#include <stddef.h>

static const double radians_per_degree = 3.14159265358979323846 / 180.0;
static const double engine_acceleration = 7.0;      /* м/с² */
static const double brake_deceleration = 12.0;      /* м/с² */
static const double rolling_deceleration = 0.35;   /* м/с² */
static const double air_drag = 0.0015;              /* 1/м */
static const double shoulder_deceleration = 4.5;    /* м/с² */
static const double shoulder_limit = 3.0;           /* м от края дороги */
static const double shoulder_steering_speed = 2.0;  /* м/с при возврате на дорогу */
static const double steering_speed = 5.0;           /* м/с поперёк трассы */
static const double full_steering_at = 18.0;         /* м/с вдоль трассы */
static const double grip_limit = 5.0;                /* м/с² */
static const double drift_factor = 0.22;             /* с */
static const double max_drift_share = 0.65;

static double clamp(double value, double lower, double upper)
{
    return fmax(lower, fmin(value, upper));
}

void update_car(Car *car, const Track *track,
                Control control, double dt, double time)
{
    if (car == NULL || track == NULL || car->finished
        || !isfinite(dt) || dt <= 0.0 || !isfinite(time) || time < dt
        || track->count < 1 || track->count > MAX_SEGMENTS
        || !isfinite(track->total_length) || track->total_length <= 0.0) {
        return;
    }

    double lap_length = track->total_length;
    double finish_distance = TOTAL_LAPS * lap_length;
    double old_distance = car->distance;
    if (!isfinite(finish_distance) || !isfinite(old_distance)
        || old_distance < 0.0 || old_distance >= finish_distance
        || !isfinite(car->speed) || !isfinite(car->lateral)) {
        return;
    }

    int index = track_segment(track, old_distance);
    if (index < 0 || index >= track->count) {
        return;
    }

    const Segment *segment = &track->segments[index];
    if (!isfinite(segment->length) || segment->length <= 0.0
        || !isfinite(segment->turn)
        || !isfinite(segment->width) || segment->width <= 0.0) {
        return;
    }

    double curvature = segment->turn * radians_per_degree / segment->length;
    if (!isfinite(curvature)) {
        return;
    }

    double half_width = segment->width / 2.0;
    double speed = clamp(car->speed, 0.0, MAX_SPEED);
    double acceleration = -rolling_deceleration - air_drag * speed * speed;
    if (control.brake) {
        acceleration -= brake_deceleration;
    } else if (control.throttle) {
        acceleration += engine_acceleration;
    }
    int off_track = fabs(car->lateral) > half_width;
    if (off_track) {
        acceleration -= shoulder_deceleration;
    }
    speed = clamp(speed + acceleration * dt, 0.0, MAX_SPEED);

    double steer = isfinite(control.steer) ? clamp(control.steer, -1.0, 1.0) : 0.0;
    double steer_rate = steering_speed * fmin(1.0, speed / full_steering_at);
    double curve_acceleration = speed * speed * curvature;
    double excess = fmax(0.0, fabs(curve_acceleration) - grip_limit);
    double drift = copysign(fmin(excess * drift_factor, steer_rate * max_drift_share),
                            curve_acceleration);
    /* Снос направлен наружу дуги, то есть против знака кривизны. */
    /* На обочине можно повернуть к дороге даже после остановки. */
    if (off_track && steer * car->lateral < 0.0) {
        steer_rate = fmax(steer_rate, shoulder_steering_speed);
    }
    double lateral_rate = steer * steer_rate - drift;

    double travel = speed * dt;
    if (!isfinite(travel)) {
        return;
    }
    double next_distance = fmin(old_distance + travel, finish_distance);
    double movement_time = dt;
    int laps = 0;

    /* Целая часть distance / lap_length через сравнение с линиями круга. */
    for (int lap = 1; lap <= TOTAL_LAPS; ++lap) {
        double line = lap * lap_length;
        if (next_distance < line) {
            break;
        }
        laps = lap;
        if (old_distance >= line) {
            continue;
        }

        double fraction = fmin(1.0, (line - old_distance) / travel);
        double crossing_time = time - dt * (1.0 - fraction);
        double lap_time = crossing_time - car->lap_start;
        if (car->best_lap == 0.0 || lap_time < car->best_lap) {
            car->best_lap = lap_time;
        }
        car->lap_start = crossing_time;

        if (lap == TOTAL_LAPS) {
            car->finished = 1;
            car->finish_time = crossing_time;
            movement_time = dt * fraction;
        }
    }

    double lateral_limit = half_width + shoulder_limit;
    car->lateral = clamp(car->lateral + lateral_rate * movement_time,
                         -lateral_limit, lateral_limit);
    car->distance = next_distance;
    car->laps = laps;
    car->speed = car->finished ? 0.0 : speed;
}
