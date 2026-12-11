CC = gcc
CFLAGS = -std=c11 -Wall -Wextra -O2
LDLIBS = -lncurses -lm

TARGET = racing

SOURCES = main.c ui.c records.c track.c physics.c bots.c
OBJECTS = $(SOURCES:.c=.o)

.PHONY: all clean run

all: $(TARGET)

$(TARGET): $(OBJECTS)
	$(CC) $(OBJECTS) -o $(TARGET) $(LDLIBS)

%.o: %.c race.h
	$(CC) $(CFLAGS) -c $< -o $@

main.o bots.o: bots.h

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(OBJECTS) $(TARGET)
