CC     ?= gcc
CFLAGS ?= -O2 -Wall -Wextra
PREFIX ?= /usr/local

wp_cam: src/wp_cam.c
	$(CC) $(CFLAGS) -o $@ $< -lm

install: wp_cam
	install -m 755 wp_cam $(PREFIX)/bin/wp_cam

clean:
	rm -f wp_cam

.PHONY: install clean
