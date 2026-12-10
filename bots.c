#include "race.h"

#include <math.h>

static const double BRAKE_DECEL = 12.0;
static const double DEG_TO_RAD = 0.017453292519943295;
static const double STOPPED_GAP_SPEED = 1.0;
static const double LANE_CLEARANCE = 1.8;
static const double FOLLOW_GAP = 8.0;
static const double PASS_FRONT_GAP = 20.0;

typedef struct {
    double cruise_speed;
    double corner_accel;
    double pass_time;
} BotProfile;

static double curvature(const Segment *segment)
{
    if (segment->length <= 0.0) {
        return 0.0;
    }
    return segment->turn * DEG_TO_RAD / segment->length;
}

static double corner_speed(const Segment *segment, const BotProfile *profile)
{
    double cruise = fmin(profile->cruise_speed, MAX_SPEED);
    double bend = fabs(curvature(segment));

    /* v^2 * |curvature| is the lateral acceleration in the turn. */
    if (bend <= profile->corner_accel / (cruise * cruise)) {
        return cruise;
    }
    return sqrt(profile->corner_accel / bend);
}

static double target_speed_for_track(const Track *track, const Car *car,
                                     int current, const BotProfile *profile,
                                     int *brake_for_turn)
{
    double position = fmod(car->distance, track->total_length);
    if (position < 0.0) {
        position += track->total_length;
    }

    /* Convert the distance around the lap to the offset within this segment. */
    for (int i = 0; i < current; ++i) {
        position -= track->segments[i].length;
    }

    double target = corner_speed(&track->segments[current], profile);
    double distance_to_entry = fmax(0.0, track->segments[current].length - position);
    double speed_squared = car->speed * car->speed;
    double margin = 2.0 + car->speed * DT;

    /* After one lap, the same limits repeat at greater distances. */
    for (int i = 1; i < track->count; ++i) {
        int next = (current + i) % track->count;
        const Segment *segment = &track->segments[next];
        double limit = corner_speed(segment, profile);
        double available = fmax(0.0, distance_to_entry - margin);
        double needed = (speed_squared - limit * limit) / (2.0 * BRAKE_DECEL);

        if (needed > 0.0 && needed >= available) {
            *brake_for_turn = 1;
        }
        target = fmin(target, sqrt(limit * limit + 2.0 * BRAKE_DECEL * available));
        distance_to_entry += segment->length;
    }
    return target;
}

static double steering_for_drift(const Car *car, const Segment *segment)
{
    /* Match update_car's drift model using the current speed. */
    const double steering_speed = 5.0;
    const double full_steering_at = 18.0;
    const double grip_limit = 5.0;
    const double drift_factor = 0.22;
    const double max_drift_share = 0.65;

    double steer_rate = steering_speed * fmin(1.0, car->speed / full_steering_at);
    if (steer_rate <= 0.0) {
        return 0.0;
    }

    double curve_accel = car->speed * car->speed * curvature(segment);
    double excess = fmax(0.0, fabs(curve_accel) - grip_limit);
    double drift = fmin(excess * drift_factor, steer_rate * max_drift_share);
    return copysign(drift / steer_rate, curve_accel);
}

/* Signed distance along the shortest arc. Positive means ahead. */
static double traffic_offset(double distance, double lap_length)
{
    double offset = fmod(distance, lap_length);
    if (offset > lap_length / 2.0) {
        offset -= lap_length;
    } else if (offset <= -lap_length / 2.0) {
        offset += lap_length;
    }
    return offset;
}

static double choose_lane(const Car cars[], int index, double lap_length,
                          double width, const BotProfile *profile, double *target_speed)
{
    const Car *car = &cars[index];
    double side = index == 1 ? -1.0 : 1.0;
    double usable = fmax(0.0, width / 2.0 - 0.45);
    double home = side * fmin(0.22 * width, usable);
    double passing_lane = -side * fmin(0.30 * width, usable);
    int already_passing = fabs(car->lateral - passing_lane) < fabs(car->lateral - home);
    int passing_lane_free = fabs(passing_lane - home) >= LANE_CLEARANCE;
    int wants_to_pass = 0;
    double home_speed = *target_speed;
    double passing_speed = *target_speed;

    for (int i = 0; i < CAR_COUNT; ++i) {
        const Car *other = &cars[i];
        if (i == index || other->finished) {
            continue;
        }

        double offset = traffic_offset(other->distance - car->distance, lap_length);
        double closing = car->speed - other->speed;
        double pass_range = FOLLOW_GAP + fmax(4.0, closing * profile->pass_time);
        double rear_clearance = FOLLOW_GAP + 1.6 * fmax(0.0, -closing);
        double closing_allowed = fmax(0.0, (offset - FOLLOW_GAP) / 1.6);
        double following_speed = other->speed + closing_allowed;

        if (fabs(other->lateral - passing_lane) < LANE_CLEARANCE) {
            double front_clearance = fmax(PASS_FRONT_GAP, pass_range);
            if (offset >= -rear_clearance && offset <= front_clearance) {
                passing_lane_free = 0;
                if (offset >= 0.0) {
                    passing_speed = fmin(passing_speed, following_speed);
                }
            }
        }

        if (fabs(other->lateral - home) >= LANE_CLEARANCE) {
            continue;
        }

        if (offset >= 0.0 && offset <= pass_range) {
            home_speed = fmin(home_speed, following_speed);

            if (*target_speed > other->speed + 0.75 || already_passing) {
                wants_to_pass = 1;
            }
        } else if (offset < 0.0 && offset >= -rear_clearance && already_passing) {
            /* Hold the passing lane until there is room to return. */
            wants_to_pass = 1;
        }
    }

    if (wants_to_pass && (passing_lane_free || already_passing)) {
        /* If both lanes are occupied during a pass, slow in the current lane. */
        *target_speed = passing_speed;
        return passing_lane;
    }
    *target_speed = home_speed;
    return home;
}

Control bot_control(const Car cars[], int index, const Track *track)
{
    static const BotProfile viper = {52.0, 8.0, 1.65};
    static const BotProfile ghost = {42.0, 5.5, 2.10};
    Control control = {0};

    if (index <= 0 || index >= CAR_COUNT || cars[index].finished
        || track->count <= 0 || track->count > MAX_SEGMENTS
        || track->total_length <= 0.0) {
        return control;
    }

    const Car *car = &cars[index];
    const BotProfile *profile = index == 1 ? &viper : &ghost;
    int current = track_segment(track, car->distance);
    if (current < 0 || current >= track->count) {
        return control;
    }

    const Segment *segment = &track->segments[current];
    int brake_for_turn = 0;
    double speed_target = target_speed_for_track(track, car, current, profile, &brake_for_turn);
    double lane = choose_lane(cars, index, track->total_length,
                              fmax(0.0, segment->width), profile, &speed_target);

    /* Counter outward drift by steering into the turn. */
    double curve_correction = steering_for_drift(car, segment);
    double steer = 0.55 * (lane - car->lateral) + curve_correction;
    control.steer = fmin(1.0, fmax(-1.0, steer));

    if (brake_for_turn || car->speed > speed_target + 0.25) {
        control.brake = 1;
    } else if (car->speed < speed_target - 0.25) {
        control.throttle = 1;
    }
    return control;
}

static int ranks_before(const Car cars[], int left, int right)
{
    const Car *a = &cars[left];
    const Car *b = &cars[right];

    if ((a->finished != 0) != (b->finished != 0)) {
        return a->finished != 0;
    }
    if (a->finished && a->finish_time != b->finish_time) {
        return a->finish_time < b->finish_time;
    }
    if (!a->finished && a->distance != b->distance) {
        return a->distance > b->distance;
    }
    return left < right;
}

Standings get_standings(const Car cars[])
{
    Standings standings = {0};

    for (int i = 0; i < CAR_COUNT; ++i) {
        int place = i;
        while (place > 0 && ranks_before(cars, i, standings.order[place - 1])) {
            standings.order[place] = standings.order[place - 1];
            --place;
        }
        standings.order[place] = i;
    }

    const Car *leader = &cars[standings.order[0]];
    for (int place = 1; place < CAR_COUNT; ++place) {
        const Car *car = &cars[standings.order[place]];
        if (leader->finished && car->finished) {
            standings.gaps[place] = fmax(0.0, car->finish_time - leader->finish_time);
        } else {
            double gap_distance = fmax(0.0, leader->distance - car->distance);
            double gap_speed = car->speed > 0.0 ? car->speed : STOPPED_GAP_SPEED;
            standings.gaps[place] = gap_distance / gap_speed;
        }
    }
    return standings;
}
