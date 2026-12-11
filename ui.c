#include "race.h"
#include <ncurses.h>
#include <math.h>
#include <locale.h>

void ui_init(void)
{
    setlocale(LC_ALL, "");
    initscr();
    cbreak();
    noecho();
    keypad(stdscr, TRUE);
    curs_set(0);

    if (has_colors()) {
        start_color();
        init_pair(1, COLOR_CYAN, COLOR_BLACK);
        init_pair(2, COLOR_GREEN, COLOR_BLACK);
        init_pair(3, COLOR_RED, COLOR_BLACK);
        init_pair(4, COLOR_YELLOW, COLOR_BLACK);
        init_pair(5, COLOR_WHITE, COLOR_BLACK);
        init_pair(6, COLOR_MAGENTA, COLOR_BLACK);
    }
}

void ui_close(void)
{
    endwin();
}

int ui_menu(void)
{
    int selected = 0;

    const char *items[] = {
        "START RACE",
        "LEADERBOARD",
        "EXIT"
    };

    timeout(-1);

    while (1) {
        clear();

        int x = COLS / 2 - 20;

        if (x < 0)
            x = 0;

        attron(COLOR_PAIR(1) | A_BOLD);

        mvprintw(3, x, "========================================");
        mvprintw(4, x, "           R A C I N G   22");
        mvprintw(5, x, "========================================");

        attroff(COLOR_PAIR(1) | A_BOLD);

        mvprintw(7, x, "        STREET CIRCUIT CHALLENGE");

        for (int i = 0; i < 3; i++) {
            if (i == selected)
                attron(COLOR_PAIR(4) | A_REVERSE);

            mvprintw(10 + i * 2, x + 10,
                     "  %s  ", items[i]);

            if (i == selected)
                attroff(COLOR_PAIR(4) | A_REVERSE);
        }

        mvprintw(18, x, "UP/DOWN - Select | ENTER - Confirm");

        refresh();

        int key = getch();

        if (key == KEY_UP)
            selected = (selected + 2) % 3;

        if (key == KEY_DOWN)
            selected = (selected + 1) % 3;

        if (key == '\n' || key == KEY_ENTER)
            return selected + 1;

        if (key == 'q' || key == 27)
            return 3;
    }
}

Control ui_input(int *quit)
{
    Control control = {0};

    static int gas_ticks = 0;
    static int brake_ticks = 0;
    static int steer_ticks = 0;
    static double last_steer = 0;

    int key;

    while ((key = getch()) != ERR) {
        switch (key) {
            case 'w':
            case 'W':
            case KEY_UP:
                gas_ticks = 8;
                brake_ticks = 0;
                break;

            case 's':
            case 'S':
            case KEY_DOWN:
                brake_ticks = 8;
                gas_ticks = 0;
                break;

            case 'a':
            case 'A':
            case KEY_LEFT:
                last_steer = -1.0;
                steer_ticks = 3;
                break;

            case 'd':
            case 'D':
            case KEY_RIGHT:
                last_steer = 1.0;
                steer_ticks = 3;
                break;

            case 'q':
            case 'Q':
            case 27:
                *quit = 1;
                break;
        }
    }

    if (*quit) {
        gas_ticks = 0;
        brake_ticks = 0;
        steer_ticks = 0;
        return control;
    }

    if (gas_ticks > 0) {
        control.throttle = 1;
        gas_ticks--;
    }

    if (brake_ticks > 0) {
        control.brake = 1;
        brake_ticks--;
    }

    if (steer_ticks > 0) {
        control.steer = last_steer;
        steer_ticks--;
    }

    return control;
}

static void draw_speedometer(double speed)
{
    double kmh = speed * 3.6;
    int bars = (int)(speed / MAX_SPEED * 20);

    if (bars < 0)
        bars = 0;

    if (bars > 20)
        bars = 20;

    attron(COLOR_PAIR(2) | A_BOLD);

    mvprintw(5, 2, "SPEED: %3.0f km/h", kmh);

    mvprintw(6, 2, "[");

    for (int i = 0; i < 20; i++)
        addch(i < bars ? '#' : '.');

    addch(']');

    attroff(COLOR_PAIR(2) | A_BOLD);
}

typedef struct {
    double left_x;
    double left_y;
    double right_x;
    double right_y;
} RoadSlice;

static RoadSlice road_slice(const Track *track, double distance)
{
    RoadSlice road;
    int segment = track_segment(track, distance);
    double half_width = track->segments[segment].width / 2.0;

    track_position(track, distance, -half_width, &road.left_x, &road.left_y);
    track_position(track, distance, half_width, &road.right_x, &road.right_y);
    return road;
}

static void draw_track(const Track *track, const Car cars[])
{
    int height = LINES - 12;
    int width = COLS - 35;

    if (height < 5 || width < 10 || track_segment(track, 0.0) < 0)
        return;

    enum { SAMPLES = 1000 };
    RoadSlice slices[SAMPLES];
    double min_x = INFINITY;
    double max_x = -INFINITY;
    double min_y = INFINITY;
    double max_y = -INFINITY;

    for (int i = 0; i < SAMPLES; i++) {
        double distance = track->total_length * ((double)i / SAMPLES);
        slices[i] = road_slice(track, distance);
        const RoadSlice *road = &slices[i];

        min_x = fmin(min_x, fmin(road->left_x, road->right_x));
        max_x = fmax(max_x, fmax(road->left_x, road->right_x));
        min_y = fmin(min_y, fmin(road->left_y, road->right_y));
        max_y = fmax(max_y, fmax(road->left_y, road->right_y));
    }

    /* Leave room around the asphalt for cars on the shoulder. */
    const double margin = 4.0;
    min_x -= margin;
    max_x += margin;
    min_y -= margin;
    max_y += margin;

    double sx = (width - 3) / fmax(max_x - min_x, 1);
    double sy = (height - 3) / fmax(max_y - min_y, 1);
    double scale = fmin(sx / 2, sy);

    attron(COLOR_PAIR(5));

    for (int i = 0; i < SAMPLES; i++) {
        const RoadSlice *road = &slices[i];
        double dx = road->right_x - road->left_x;
        double dy = road->right_y - road->left_y;
        int steps = (int)ceil(hypot(dx * 2.0, dy) * scale * 2.0);
        if (steps < 1)
            steps = 1;

        for (int j = 0; j <= steps; j++) {
            double fraction = (double)j / steps;
            double x = road->left_x + dx * fraction;
            double y = road->left_y + dy * fraction;
            int col = 2 + (int)((x - min_x) * scale * 2);
            int row = 9 + (int)((y - min_y) * scale);

            if (row >= 9 && row < LINES - 2 && col >= 0 && col < width)
                mvaddch(row, col, '.');
        }
    }

    attroff(COLOR_PAIR(5));

    /* At distance zero, the track points along +X. */
    const RoadSlice *start = &slices[0];
    int start_col = 2 + (int)((start->left_x - min_x) * scale * 2);
    int first_row = 9 + (int)((start->left_y - min_y) * scale);
    int last_row = 9 + (int)((start->right_y - min_y) * scale);

    attron(COLOR_PAIR(4) | A_BOLD);

    if (start_col >= 0 && start_col < width) {
        for (int row = first_row; row <= last_row; row++) {
            if (row >= 9 && row < LINES - 2)
                mvaddch(row, start_col, 'S');
        }
    }

    attroff(COLOR_PAIR(4) | A_BOLD);

    for (int i = CAR_COUNT - 1; i >= 0; i--) {
        double x, y;

        track_position(track, cars[i].distance,
                       cars[i].lateral, &x, &y);

        int col = 2 + (int)((x - min_x) * scale * 2);
        int row = 9 + (int)((y - min_y) * scale);

        int color = i == 0 ? 2 : (i == 1 ? 3 : 6);

        attron(COLOR_PAIR(color) | A_BOLD);

        if (row >= 9 && row < LINES - 2 &&
            col >= 0 && col < width)
            mvaddch(row, col, i == 0 ? 'P' : '0' + i);

        attroff(COLOR_PAIR(color) | A_BOLD);
    }
}

void ui_draw(const Track *track, const Car cars[],
             Standings standings, double time)
{
    erase();

    if (COLS < 65 || LINES < 24) {
        mvprintw(0, 0, "Enlarge terminal to 65x24.");
        refresh();
        return;
    }

    attron(COLOR_PAIR(1) | A_BOLD);

    mvprintw(1, 2, "RACING 22 | LIVE SESSION");

    attroff(COLOR_PAIR(1) | A_BOLD);

    int lap = cars[0].laps + 1;

    if (lap > TOTAL_LAPS)
        lap = TOTAL_LAPS;

    mvprintw(3, 2, "LAP %d/%d   TIME %06.1f s",
             lap, TOTAL_LAPS, time);

    draw_speedometer(cars[0].speed);
    draw_track(track, cars);

    int x = COLS - 32;

    attron(COLOR_PAIR(4) | A_BOLD);

    mvprintw(3, x, "LIVE STANDINGS");

    attroff(COLOR_PAIR(4) | A_BOLD);

    for (int i = 0; i < CAR_COUNT; i++) {
        int id = standings.order[i];

        mvprintw(5 + i * 2, x, "%d. %-8s",
                 i + 1, cars[id].name);

        if (i == 0)
            printw(" LEADER");
        else
            printw(" +%.1f s", standings.gaps[i]);
    }

    mvprintw(13, x, "P - Player");
    mvprintw(14, x, "1 - Viper");
    mvprintw(15, x, "2 - Ghost");
    mvprintw(16, x, "S - Start");

    if (cars[0].best_lap > 0)
        mvprintw(18, x, "BEST LAP: %.2f s",
                 cars[0].best_lap);

    int segment = track_segment(track, cars[0].distance);

    if (segment >= 0 && segment < track->count) {
        if (fabs(cars[0].lateral) >
            track->segments[segment].width / 2.0) {

            attron(COLOR_PAIR(3) | A_BOLD);
            mvprintw(8, 2, "OFF TRACK! Steer %s",
                     cars[0].lateral > 0.0 ? "left (A)" : "right (D)");
            attroff(COLOR_PAIR(3) | A_BOLD);
        }
    }

    if (cars[0].finished)
        mvprintw(8, 2, "FINISHED! Waiting for rivals...");

    mvprintw(LINES - 1, 2,
             "W/S - Gas/Brake | A/D - Steer | Q - Quit");

    refresh();
}

void ui_results(const Car cars[], Standings standings)
{
    clear();

    attron(COLOR_PAIR(4) | A_BOLD);
    mvprintw(3, 5, "========== RACE RESULTS ==========");
    attroff(COLOR_PAIR(4) | A_BOLD);

    for (int i = 0; i < CAR_COUNT; i++) {
        int id = standings.order[i];

        mvprintw(6 + i * 2, 5,
                 "%d. %-10s %8.2f s",
                 i + 1, cars[id].name,
                 cars[id].finish_time);
    }

    if (standings.order[0] == 0) {
        attron(COLOR_PAIR(2) | A_BOLD);
        mvprintw(14, 5, "YOU WIN!");
        attroff(COLOR_PAIR(2) | A_BOLD);
    } else {
        mvprintw(14, 5, "RACE COMPLETED");
    }

    mvprintw(17, 5, "Press any key to return...");

    refresh();
    timeout(-1);
    getch();
}
