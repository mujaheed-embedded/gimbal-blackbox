CC      = gcc
CFLAGS  = -std=c11 -Wall -Wextra -Wpedantic -O2
SAN     = -fsanitize=address,undefined -g
SRCS    = main.c ring.c store.c report.c

all: blackbox calc

blackbox: $(SRCS) blackbox.h
	$(CC) $(CFLAGS) $(SAN) $(SRCS) -o blackbox

calc: calc.c
	$(CC) $(CFLAGS) calc.c -o calc

test: blackbox
	./blackbox test

report: blackbox
	./blackbox report

clean:
	rm -f *.o blackbox calc

.PHONY: all test report clean