#include "race.h"
#include "bots.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <ncurses.h>

static void race(void)
{
    Track track = {0};

    if (!load_track("track.txt", &track)) {
        clear();
        printw("Cannot load track.txt");
        printw("\nPress any key...");
        refresh();
        timeout(-1);
        getch();
        return;
    }

    Car cars[CAR_COUNT] = {0};

    strcpy(cars[0].name, "PLAYER");
    strcpy(cars[1].name, "VIPER");
    strcpy(cars[2].name, "GHOST");

    cars[0].lateral = 0.0;
    cars[1].lateral = -2.0;
    cars[2].lateral = 2.0;

    double bot_finish_targets[CAR_COUNT] = {0};
    for (int i = 1; i < CAR_COUNT; i++) {
        bot_finish_targets[i] = 25.0 + 9.95 * ((double)rand() / RAND_MAX);
    }

    double time = 0.0;
    int quit = 0;

    timeout(0);

    while (!quit) {
        Control controls[CAR_COUNT];

        controls[0] = ui_input(&quit);

        if (quit)
            break;

        for (int i = 1; i < CAR_COUNT; i++) {
            controls[i] = bot_control_for_finish(cars, i, &track,
                                                 bot_finish_targets[i] - time);
        }

        time += DT;

        for (int i = 0; i < CAR_COUNT; i++) {
            if (!cars[i].finished) {
                update_car(&cars[i], &track,
                           controls[i], DT, time);
            }
        }

        Standings standings = get_standings(cars);

        ui_draw(&track, cars, standings, time);

        int finished = 0;

        for (int i = 0; i < CAR_COUNT; i++)
            finished += cars[i].finished;

        if (finished == CAR_COUNT)
            break;

        napms(50);
    }

    timeout(-1);

    if (!quit) {
        save_record(cars[0].finish_time);
        ui_results(cars, get_standings(cars));
    }
}

int main(void)
{
    srand((unsigned)time(NULL));
    ui_init();

    int running = 1;

    while (running) {
        switch (ui_menu()) {
            case 1:
                race();
                break;

            case 2:
                show_records();
                break;

            case 3:
                running = 0;
                break;
        }
    }

    ui_close();

    return 0;
}
