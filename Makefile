# Tests that need no hardware: the firmware's C modules compiled for a PC, plus the Python tools' own checks.
#   make test        needs a C compiler, Python 3 and numpy
CC      ?= cc
CFLAGS  ?= -std=gnu11 -Wall -Wextra -O2
SRC     := firmware/src
OUT     := build-tests
PY      ?= python3

.PHONY: test test-c test-py clean
test: test-c test-py

test-c:
	@mkdir -p $(OUT)
	# The final glove is soldered, so it ships with the floating-pin guard off. The test turns it on to cover that code too.
	$(CC) $(CFLAGS) -DCURSOR_FLOAT_GUARD=1 -I $(SRC) -o $(OUT)/test_cursor tests/test_cursor.c $(SRC)/cursor.c -lm && $(OUT)/test_cursor
	$(CC) $(CFLAGS) -I $(SRC) -o $(OUT)/test_imu tests/test_imu.c $(SRC)/imu.c -lm && $(OUT)/test_imu
	$(CC) $(CFLAGS) -I $(SRC) -o $(OUT)/test_battery tests/test_battery.c $(SRC)/battery.c -lm && $(OUT)/test_battery
	$(CC) $(CFLAGS) -I $(SRC) -o $(OUT)/test_tf_packet tests/test_tf_packet.c $(SRC)/tf_packet.c -lm && $(OUT)/test_tf_packet
	$(CC) $(CFLAGS) -I $(SRC) -o $(OUT)/test_session_log tests/test_session_log.c $(SRC)/session_log.c $(SRC)/tf_packet.c -lm && $(OUT)/test_session_log
	$(CC) $(CFLAGS) -I $(SRC) -o $(OUT)/test_tremor_filter tests/test_tremor_filter.c $(SRC)/tremor_filter.c $(SRC)/cursor_stub.c $(SRC)/tf_packet.c -lm && $(OUT)/test_tremor_filter

test-py:
	$(PY) tests/test_tfpacket.py
	$(PY) tests/test_game_bridge.py
	$(PY) tools/ble_receiver.py --selftest
	$(PY) tools/ble_control.py --selftest
	$(PY) tools/glove_mouse.py --selftest
	$(PY) tools/progress.py --selftest
	$(PY) tools/check_tremor_c.py

clean:
	rm -rf $(OUT)
