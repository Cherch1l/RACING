#include "race.h"

#include <ctype.h>
#include <errno.h>
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static const double radians_per_degree = 3.14159265358979323846 / 180.0;

typedef struct {
    double x;
    double y;
    double heading; /* Degrees, measured clockwise from +X. */
} TrackPoint;

/* Advance along the centerline by part or all of one segment. */
static void advance(TrackPoint *point, const Segment *segment, double length)
{
    double turn = segment->turn * (length / segment->length);
    double half_turn = turn / 2.0;
    double half_angle = half_turn * radians_per_degree;
    double middle = (point->heading + remainder(half_turn, 360.0))
                    * radians_per_degree;
    double chord = length;

    /* For a circular arc, the chord points along the middle heading.
       sin(a) / a approaches 1 for a very small angle. */
    if (fabs(half_angle) > 1e-8) {
        double reduced_angle = remainder(half_turn, 360.0) * radians_per_degree;
        chord *= sin(reduced_angle) / half_angle;
    }

    point->x += chord * cos(middle);
    point->y += chord * sin(middle);
    point->heading = remainder(point->heading + remainder(turn, 360.0), 360.0);
}

/* Read one line, growing the buffer when needed. 0 means EOF, -1 an error. */
static int read_line(FILE *file, char **line, size_t *capacity)
{
    size_t length = 0;
    int ch;

    while ((ch = fgetc(file)) != EOF && ch != '\n') {
        if (ch == '\0') {
            return -1;
        }
        if (length + 1 >= *capacity) {
            if (*capacity > SIZE_MAX / 2) {
                return -1;
            }
            size_t new_capacity = *capacity == 0 ? 128 : *capacity * 2;
            char *new_line = realloc(*line, new_capacity);
            if (new_line == NULL) {
                return -1;
            }
            *line = new_line;
            *capacity = new_capacity;
        }
        (*line)[length++] = (char)ch;
    }

    if (ch == EOF && ferror(file)) {
        return -1;
    }
    if (ch == EOF && length == 0) {
        return 0;
    }
    if (length == 0) {
        return -1;
    }

    (*line)[length] = '\0';
    return 1;
}

static int read_segment(const char *line, Segment *segment)
{
    double values[3];
    for (int i = 0; i < 3; i++) {
        char *end;
        errno = 0;
        values[i] = strtod(line, &end);
        if (end == line || errno == ERANGE || !isfinite(values[i])) {
            return 0;
        }
        if (i < 2 && !isspace((unsigned char)*end)) {
            return 0;
        }
        line = end;
    }

    while (isspace((unsigned char)*line)) {
        line++;
    }
    if (*line != '\0' || values[0] <= 0.0 || values[2] <= 0.0) {
        return 0;
    }

    *segment = (Segment){values[0], values[1], values[2]};
    return 1;
}

static int valid_track(const Track *track)
{
    if (track == NULL || track->count <= 0 || track->count > MAX_SEGMENTS
        || !isfinite(track->total_length) || track->total_length <= 0.0) {
        return 0;
    }

    TrackPoint end = {0};
    double length = 0.0;

    for (int i = 0; i < track->count; i++) {
        const Segment *segment = &track->segments[i];
        if (!isfinite(segment->length) || segment->length <= 0.0
            || !isfinite(segment->turn)
            || !isfinite(segment->width) || segment->width <= 0.0) {
            return 0;
        }

        double next_length = length + segment->length;
        if (!isfinite(next_length) || next_length <= length) {
            return 0;
        }
        length = next_length;
        advance(&end, segment, segment->length);
    }

    const double position_tolerance = 1e-6 + length * 1e-10;
    const double heading_tolerance = 1e-6; /* Degrees. */
    return fabs(length - track->total_length) <= length * (8.0 * DBL_EPSILON)
           && hypot(end.x, end.y) <= position_tolerance
           && fabs(end.heading) <= heading_tolerance;
}

int load_track(const char *filename, Track *track)
{
    if (track == NULL) {
        return 0;
    }
    *track = (Track){0};
    if (filename == NULL) {
        return 0;
    }

    /* Read in binary mode so that every byte in the file is validated. */
    FILE *file = fopen(filename, "rb");
    if (file == NULL) {
        return 0;
    }

    Track loaded = {0};
    char *line = NULL;
    size_t capacity = 0;
    int result;

    while ((result = read_line(file, &line, &capacity)) == 1) {
        if (loaded.count == MAX_SEGMENTS
            || !read_segment(line, &loaded.segments[loaded.count])) {
            result = -1;
            break;
        }
        loaded.total_length += loaded.segments[loaded.count].length;
        loaded.count++;
    }

    free(line);
    if (fclose(file) != 0 || result != 0 || !valid_track(&loaded)) {
        return 0;
    }

    *track = loaded;
    return 1;
}

/* Return the segment and the distance from its start. */
static int locate_segment(const Track *track, double distance, double *offset)
{
    if (!isfinite(distance) || !valid_track(track)) {
        return -1;
    }

    double lap_distance = fmod(distance, track->total_length);
    if (lap_distance < 0.0) {
        lap_distance += track->total_length;
    }
    if (lap_distance >= track->total_length) {
        lap_distance = 0.0;
    }

    double start = 0.0;
    for (int i = 0; i < track->count; i++) {
        double length = track->segments[i].length;
        double end = start + length;
        if (lap_distance < end || i == track->count - 1) {
            *offset = fmin(lap_distance - start, length);
            return i;
        }
        start = end;
    }
    return -1;
}

int track_segment(const Track *track, double distance)
{
    double offset;
    return locate_segment(track, distance, &offset);
}

void track_position(const Track *track, double distance, double lateral,
                    double *x, double *y)
{
    if (x != NULL) {
        *x = 0.0;
    }
    if (y != NULL) {
        *y = 0.0;
    }

    double offset;
    int index = locate_segment(track, distance, &offset);
    if (index < 0 || !isfinite(lateral)) {
        return;
    }

    TrackPoint point = {0};
    for (int i = 0; i < index; i++) {
        advance(&point, &track->segments[i], track->segments[i].length);
    }
    advance(&point, &track->segments[index], offset);

    double angle = point.heading * radians_per_degree;
    if (x != NULL) {
        *x = point.x - lateral * sin(angle);
    }
    if (y != NULL) {
        *y = point.y + lateral * cos(angle);
    }
}
