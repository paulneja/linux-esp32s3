# SPDX-License-Identifier: GPL-2.0
CFLAGS ?= -O2 -g
override CFLAGS += -Wall -Wextra -fsanitize=address,undefined

harness: harness.c ../../../drivers/misc/c6link_proto.h
	$(CC) $(CFLAGS) -o $@ harness.c

run: harness
	./harness
	./harness 4000000 7
	./harness 100000 99
	./harness 2000000 5 attach

clean:
	rm -f harness
