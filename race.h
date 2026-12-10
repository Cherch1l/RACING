#ifndef RACE_H
#define RACE_H

#define MAX_SEGMENTS 100
#define CAR_COUNT 3
#define TOTAL_LAPS 3
#define DT 0.05
#define MAX_SPEED 60.0

typedef struct {
    double length;
    double turn;
    double width;
} Segment;

typedef struct {
    Segment segments[MAX_SEGMENTS];
    int count;
    double total_length;
} Track;

typedef struct {
    char name[32];
    double distance;
    double speed;
    double lateral;
    int laps;
    int finished;
    double finish_time;
    double lap_start;
    double best_lap;
} Car;

typedef struct {
    int throttle;
    int brake;
    double steer;
} Control;

typedef struct {
    int order[CAR_COUNT];
    double gaps[CAR_COUNT];
} Standings;

int load_track(const char *filename, Track *track);

int track_segment(const Track *track, double distance);

void track_position(const Track *track, double distance,
                    double lateral, double *x, double *y);

void update_car(Car *car, const Track *track,
                Control control, double dt, double time);

Control bot_control(const Car cars[], int index,
                    const Track *track);

Standings get_standings(const Car cars[]);

void ui_init(void);
void ui_close(void);
int ui_menu(void);
Control ui_input(int *quit);

void ui_draw(const Track *track, const Car cars[],
             Standings standings, double time);

void ui_results(const Car cars[], Standings standings);

void save_record(double time);
void show_records(void);

#endif

