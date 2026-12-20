# HelioGrid PC software - build with MSYS2 MinGW (UCRT64) GCC.
#
#   make            console program   -> build/heliogrid.exe
#   make test       build and run all unit + integration tests
#   make gui        program with the raylib window (needs raylib)
#   make sim        build, then run 60 s in simulation mode
#   make clean
#
# Use the MSYS2 "make" (C:\msys64\usr\bin), run from PowerShell or cmd.
# mingw32-make fails on folders with Hebrew letters; running MSYS2 make from
# Git Bash loses the TMP variable (gcc then cannot create temporary files).
#
# Each program is built with ONE gcc command from all its sources. For a
# project of this size that takes about a second, and it keeps the Makefile
# free of shell commands that differ between PowerShell, cmd and bash.

CC      ?= gcc
ifeq ($(CC),cc)
CC      := gcc
endif
CFLAGS  := -std=c11 -Wall -Wextra -Wpedantic -O2 -g -Iinclude
LDLIBS  := -lm

# Every module except main.c (the tests have their own main).
LIB_SRC := src/serial.c src/platform.c src/protocol.c src/parser.c \
           src/buffer.c src/data_manager.c src/logger.c \
           src/energy_analysis.c src/pid_analysis.c src/application.c \
           src/dashboard.c src/simulator.c
HEADERS := include/config.h include/system_state.h include/serial.h include/platform.h \
           include/protocol.h include/parser.h include/buffer.h include/data_manager.h \
           include/logger.h include/energy_analysis.h include/pid_analysis.h \
           include/application.h include/dashboard.h include/simulator.h

TEST_SRC := tests/test_main.c tests/test_buffer.c tests/test_protocol_parser.c \
            tests/test_data.c tests/test_analysis.c tests/test_app.c \
            tests/test_transport.c

APP      := build/heliogrid.exe
APP_GUI  := build/heliogrid_gui.exe
TESTS    := build/test_runner.exe

RAYLIB_LIBS := -lraylib -lopengl32 -lgdi32 -lwinmm

.PHONY: all test gui sim clean

all: $(APP)

$(APP): src/main.c $(LIB_SRC) $(HEADERS)
	$(CC) $(CFLAGS) -o $@ src/main.c $(LIB_SRC) $(LDLIBS)

$(TESTS): $(TEST_SRC) $(LIB_SRC) $(HEADERS)
	$(CC) $(CFLAGS) -Itests -o $@ $(TEST_SRC) $(LIB_SRC) $(LDLIBS)

test: $(TESTS)
	./$(TESTS)

gui: $(APP_GUI)

$(APP_GUI): src/main.c src/dashboard_gui.c $(LIB_SRC) $(HEADERS)
	$(CC) $(CFLAGS) -DHG_WITH_RAYLIB -o $@ src/main.c src/dashboard_gui.c $(LIB_SRC) $(RAYLIB_LIBS) $(LDLIBS)

sim: $(APP)
	./$(APP) --sim --duration 60

clean:
	-rm -f build/*.exe 2>/dev/null || del /Q build\*.exe
