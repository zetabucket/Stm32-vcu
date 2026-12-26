# Host tests for the RX-7 cores (keypads, weld watchdog). Run: make -C test/rx7
CC     = gcc
CFLAGS = -std=c99 -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined -g -I../../include

all: test_gh_keypad test_weld_core

test_gh_keypad: test_gh_keypad.c ../../src/rx7/gh_keypad.c ../../include/rx7/gh_keypad.h
	$(CC) $(CFLAGS) -o $@ test_gh_keypad.c ../../src/rx7/gh_keypad.c
	./$@

test_weld_core: test_weld_core.c ../../src/rx7/weld_core.c ../../include/rx7/weld_core.h
	$(CC) $(CFLAGS) -o $@ test_weld_core.c ../../src/rx7/weld_core.c -lm
	./$@

clean:
	rm -f test_gh_keypad test_weld_core

.PHONY: all clean
