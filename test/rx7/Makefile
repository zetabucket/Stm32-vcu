# Host tests for the RX-7 keypad core. Run: make -C test/rx7
CC     = gcc
CFLAGS = -std=c99 -Wall -Wextra -Werror -pedantic -fsanitize=address,undefined -g -I../../include

test_gh_keypad: test_gh_keypad.c ../../src/rx7/gh_keypad.c ../../include/rx7/gh_keypad.h
	$(CC) $(CFLAGS) -o $@ test_gh_keypad.c ../../src/rx7/gh_keypad.c
	./$@

clean:
	rm -f test_gh_keypad

.PHONY: clean
