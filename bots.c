#include "bots.h"

#include <math.h>

static const double BRAKE_DECEL = 12.0;
static const double DEG_TO_RAD = 0.017453292519943295;
static const double STOPPED_GAP_SPEED = 1.0;
static const double LANE_CLEARANCE = 1.8;
static const double FOLLOW_GAP = 8.0;
static const double SIDE_BY_SIDE_GAP = 6.0;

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

static double lane_speed(const Car cars[], int index, double lap_length,
                         double lane, const BotProfile *profile, double target_speed)
{
    const Car *car = &cars[index];
    double lane_min = fmin(car->lateral, lane);
    double lane_max = fmax(car->lateral, lane);

    for (int i = 0; i < CAR_COUNT; ++i) {
        const Car *other = &cars[i];
        if (i == index || other->finished) {
            continue;
        }

        double offset = traffic_offset(other->distance - car->distance, lap_length);
        if (fabs(lane - car->lateral) > LANE_CLEARANCE
            && fabs(offset) < SIDE_BY_SIDE_GAP
            && other->lateral > lane_min - LANE_CLEARANCE
            && other->lateral < lane_max + LANE_CLEARANCE) {
            return -1.0; /* Wait until there is room to move across. */
        }

        if (offset >= 0.0 && fabs(other->lateral - lane) < LANE_CLEARANCE) {
            double gap = fmax(0.0, offset - FOLLOW_GAP);
            double following_speed = other->speed + gap / profile->pass_time;
            target_speed = fmin(target_speed, following_speed);
        }
    }
    return target_speed;
}

static double choose_lane(const Car cars[], int index, double lap_length,
                          const Segment *segment, const BotProfile *profile,
                          double *target_speed)
{
    double width = fmax(0.0, segment->width);
    double outer = fmin(width / 3.0, fmax(0.0, width / 2.0 - 0.45));
    double inner = outer * 0.20;
    double side = index == 1 ? -1.0 : 1.0;
    /* Stagger the preferred lines so the bots can race side by side. */
    int use_outer = (index == 1) == (segment->turn == 0.0);
    double current_lane = cars[index].lateral;
    double lanes[] = {side * (use_outer ? outer : inner), side * outer,
                      -side * outer, current_lane};
    double best_lane = current_lane;
    double best_speed = -1.0;
    for (unsigned i = 0; i < sizeof lanes / sizeof lanes[0]; i++) {
        double speed = lane_speed(cars, index, lap_length, lanes[i],
                                  profile, *target_speed);
        if (speed >= 0.0 && (best_speed < 0.0 || speed > best_speed + 0.75)) {
            best_speed = speed;
            best_lane = lanes[i];
        }
    }
    *target_speed = best_speed;
    return best_lane;
}

static Control drive_bot(const Car cars[], int index, const Track *track,
                         const BotProfile *profile)
{
    Control control = {0};

    if (index <= 0 || index >= CAR_COUNT || cars[index].finished
        || track->count <= 0 || track->count > MAX_SEGMENTS
        || track->total_length <= 0.0) {
        return control;
    }

    const Car *car = &cars[index];
    int current = track_segment(track, car->distance);
    if (current < 0 || current >= track->count) {
        return control;
    }

    const Segment *segment = &track->segments[current];
    int brake_for_turn = 0;
    double speed_target = target_speed_for_track(track, car, current, profile, &brake_for_turn);
    double lane = choose_lane(cars, index, track->total_length,
                              segment, profile, &speed_target);

    /* Counter outward drift by steering into the turn. */
    double curve_correction = 0.04 * car->speed * car->speed * curvature(segment);
    curve_correction = fmin(0.65, fmax(-0.65, curve_correction));
    double steer = 0.55 * (lane - car->lateral) + curve_correction;
    control.steer = fmin(1.0, fmax(-1.0, steer));

    if (brake_for_turn || car->speed > speed_target + 0.25) {
        control.brake = 1;
    } else if (car->speed < speed_target - 0.25) {
        control.throttle = 1;
    }
    return control;
}

Control bot_control(const Car cars[], int index, const Track *track)
{
    static const BotProfile viper = {60.0, 130.0, 1.65};
    static const BotProfile ghost = {57.0, 108.0, 1.85};
    return drive_bot(cars, index, track, index == 1 ? &viper : &ghost);
}

Control bot_control_for_finish(const Car cars[], int index, const Track *track,
                               double seconds_remaining)
{
    if (index <= 0 || index >= CAR_COUNT) {
        return (Control){0};
    }

    /* Recalculate the pace from the distance left so a bot can recover lost time. */
    double distance_remaining = TOTAL_LAPS * track->total_length - cars[index].distance;
    double pace = distance_remaining / fmax(DT, seconds_remaining);
    BotProfile profile = {fmin(MAX_SPEED, fmax(8.0, pace)), 142.0, 1.75};
    return drive_bot(cars, index, track, &profile);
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
