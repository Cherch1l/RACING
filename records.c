#include "race.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <ctype.h>
#include <ncurses.h>

#define MAX_RECORDS 10

static int compare(const void *a, const void *b)
{
    double x = *(const double *)a;
    double y = *(const double *)b;

    return (x > y) - (x < y);
}

static int read_records(double records[])
{
    FILE *file = fopen("records.txt", "r");

    if (file == NULL)
        return 0;

    int count = 0;
    char line[128];

    while (fgets(line, sizeof(line), file)) {
        char *end;
        double value = strtod(line, &end);

        if (end == line)
            continue;

        while (isspace((unsigned char)*end))
            end++;

        if (*end != '\0' ||
            !isfinite(value) || value <= 0)
            continue;

        if (count < MAX_RECORDS) {
            records[count++] = value;
        } else {
            int worst = 0;

            for (int i = 1; i < count; i++) {
                if (records[i] > records[worst])
                    worst = i;
            }

            if (value < records[worst])
                records[worst] = value;
        }
    }

    fclose(file);

    qsort(records, count, sizeof(double), compare);

    return count;
}

void save_record(double time)
{
    if (!isfinite(time) || time <= 0)
        return;

    double records[MAX_RECORDS + 1];

    int count = read_records(records);

    records[count++] = time;

    qsort(records, count, sizeof(double), compare);

    if (count > MAX_RECORDS)
        count = MAX_RECORDS;

    FILE *file = fopen("records.txt", "w");

    if (file == NULL) {
        clear();
        printw("Cannot save records.");
        printw("\nPress any key...");
        refresh();
        getch();
        return;
    }

    for (int i = 0; i < count; i++)
        fprintf(file, "%.3f\n", records[i]);

    fclose(file);
}

void show_records(void)
{
    double records[MAX_RECORDS];

    int count = read_records(records);

    clear();

    attron(COLOR_PAIR(4) | A_BOLD);

    mvprintw(2, 5, "======= LEADERBOARD =======");

    attroff(COLOR_PAIR(4) | A_BOLD);

    if (count == 0)
        mvprintw(5, 5, "No records yet.");

    for (int i = 0; i < count; i++) {
        int minutes = (int)(records[i] / 60);
        double seconds = records[i] - minutes * 60;

        mvprintw(5 + i, 5, "%2d.    %02d:%06.3f",
                 i + 1, minutes, seconds);
    }

    mvprintw(17, 5, "Press any key to return...");

    refresh();
    timeout(-1);
    getch();
}
