# Host tests for the RX-7 cores (keypads, contactor watchdog). Run: make -C test/rx7
CC     = gcc
CFLAGS = -std=c99 -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined -g -I../../include

all: test_gh_keypad test_contmon_core test_fault_core

test_gh_keypad: test_gh_keypad.c ../../src/rx7/gh_keypad.c ../../include/rx7/gh_keypad.h
	$(CC) $(CFLAGS) -o $@ test_gh_keypad.c ../../src/rx7/gh_keypad.c
	./$@

test_contmon_core: test_contmon_core.c ../../src/rx7/contmon_core.c ../../include/rx7/contmon_core.h
	$(CC) $(CFLAGS) -o $@ test_contmon_core.c ../../src/rx7/contmon_core.c -lm
	./$@

test_fault_core: test_fault_core.c ../../src/rx7/fault_core.c ../../include/rx7/fault_core.h ../../include/rx7/contmon_core.h
	$(CC) $(CFLAGS) -o $@ test_fault_core.c ../../src/rx7/fault_core.c -lm
	./$@

clean:
	rm -f test_gh_keypad test_contmon_core test_fault_core

.PHONY: all clean
