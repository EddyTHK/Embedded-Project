# Recovered application behaviour and representation tests (no hardware).
#   make -C testing/host            build and run everything
#   make -C testing/host test_s1    only Buddy 1's tests (likewise test_s2 .. test_s5,
#                                   test_mission for the shared mission controller)
COMMON := ../../app_program
SANITIZERS ?= -fsanitize=address,undefined
CFLAGS := -std=c11 -Wall -Wextra -Werror -Wconversion -Wno-sign-conversion \
          -DCAR_HOST_TEST -I$(COMMON) -I../../app_program/subsystem1 -O1 -g $(SANITIZERS)

CAR := ../../app_program
LOGIC_SRCS := $(CAR)/subsystem2/quad.c $(CAR)/subsystem2/motion_ctrl.c $(CAR)/subsystem3/code39.c $(CAR)/subsystem3/edge_filter.c \
              $(CAR)/subsystem3/line_logic.c $(CAR)/subsystem4/terrain.c \
              $(CAR)/subsystem5/obstacle_logic.c $(CAR)/mission_fsm.c
LOGIC_INC  := -I$(CAR) -I$(CAR)/subsystem2 -I$(CAR)/subsystem3 -I$(CAR)/subsystem4 \
              -I$(CAR)/subsystem5 -I$(CAR)

all: run

test_foundation: test_foundation.c $(CAR)/subsystem1/bitpack.c $(CAR)/subsystem1/telem_codec.c \
                 $(wildcard $(COMMON)/*.h) $(wildcard $(CAR)/subsystem1/*.h)
	$(CC) $(CFLAGS) -o $@ test_foundation.c $(CAR)/subsystem1/bitpack.c $(CAR)/subsystem1/telem_codec.c

test_car_logic: test_car_logic.c sample_barcodes.h $(LOGIC_SRCS) $(wildcard $(CAR)/*/*.h)
	$(CC) $(CFLAGS) -Wno-conversion -Wno-missing-field-initializers $(LOGIC_INC) -o $@ test_car_logic.c $(LOGIC_SRCS) -lm

test_barcode_capture: $(CAR)/subsystem2/motion_ctrl.c test_barcode_capture.c sample_barcodes.h $(CAR)/subsystem3/line_task.c $(CAR)/subsystem3/code39.c $(CAR)/subsystem3/edge_filter.c $(CAR)/subsystem3/line_logic.c $(CAR)/car_status.c $(CAR)/mission_fsm.c $(CAR)/mission_fsm.h $(CAR)/car_config.h
	$(CC) $(CFLAGS) -Wno-conversion $(LOGIC_INC) -I../integration/stubs -o $@ test_barcode_capture.c $(CAR)/subsystem2/motion_ctrl.c $(CAR)/subsystem3/code39.c $(CAR)/subsystem3/edge_filter.c $(CAR)/subsystem3/line_logic.c $(CAR)/car_status.c $(CAR)/mission_fsm.c

test_mqtt_barcode: test_mqtt_barcode.c $(CAR)/subsystem1/telemetry_task.c $(CAR)/subsystem3/line_task.c $(LOGIC_SRCS) $(wildcard $(CAR)/*.h)
	$(CC) $(CFLAGS) -Wno-conversion $(LOGIC_INC) -I../integration/stubs -o $@ test_mqtt_barcode.c $(CAR)/subsystem3/line_task.c $(CAR)/car_status.c $(CAR)/subsystem1/bitpack.c $(CAR)/subsystem1/telem_codec.c $(LOGIC_SRCS) -lm

test_mqtt_mapping_transport: test_mqtt_mapping_transport.c $(CAR)/subsystem1/car_net.c $(wildcard $(CAR)/*.h)
	$(CC) $(CFLAGS) -Wno-conversion -Imqtt_stubs -o $@ test_mqtt_mapping_transport.c $(CAR)/subsystem1/bitpack.c $(CAR)/subsystem1/telem_codec.c

# Buddy 1 / NFR5: reconnect backoff, publish path and offline buffer (host doubles only).
test_net_recovery: test_net_recovery.c $(CAR)/subsystem1/car_net.c $(CAR)/subsystem1/telem_ring.c $(wildcard $(CAR)/*.h)
	$(CC) $(CFLAGS) -Wno-conversion -Imqtt_stubs -I../integration/stubs -o $@ test_net_recovery.c $(CAR)/subsystem1/telem_ring.c $(CAR)/subsystem1/bitpack.c $(CAR)/subsystem1/telem_codec.c

# The on-target checks of app_program/subsystemN/subsystemN_test.c, run on the PC
# with APP_TEST=1 and the kernel/monitor stubs (the same code the TEST=1 image runs).
ON_TARGET_SRCS := $(foreach n,1 2 3 4 5,$(CAR)/subsystem$(n)/subsystem$(n)_test.c) \
                  $(CAR)/subsystem1/bitpack.c $(CAR)/subsystem1/telem_codec.c \
                  $(filter-out $(CAR)/mission_fsm.c,$(LOGIC_SRCS))
test_on_target: test_on_target.c $(ON_TARGET_SRCS) $(wildcard $(CAR)/*.h) $(wildcard $(CAR)/*/*.h)
	$(CC) $(CFLAGS) -Wno-conversion -DAPP_TEST=1 $(LOGIC_INC) -I../integration/stubs -o $@ test_on_target.c $(ON_TARGET_SRCS) -lm

ALL_TESTS := test_foundation test_car_logic test_barcode_capture test_mqtt_barcode \
             test_mqtt_mapping_transport test_net_recovery test_on_target

# One target per subsystem owner.
test_s1: test_foundation test_mqtt_mapping_transport test_mqtt_barcode test_net_recovery test_on_target
	./test_foundation
	./test_mqtt_mapping_transport
	./test_mqtt_barcode
	./test_net_recovery
	./test_on_target 1

test_s2: test_car_logic test_on_target
	./test_car_logic s2
	./test_on_target 2

test_s3: test_car_logic test_barcode_capture test_on_target
	./test_car_logic s3
	./test_barcode_capture
	./test_on_target 3

test_s4: test_car_logic test_on_target
	./test_car_logic s4
	./test_on_target 4

test_s5: test_car_logic test_on_target
	./test_car_logic s5
	./test_on_target 5

test_mission: test_car_logic
	./test_car_logic mission

run: $(ALL_TESTS)
	./test_foundation
	./test_car_logic
	./test_barcode_capture
	./test_mqtt_barcode
	./test_mqtt_mapping_transport
	./test_net_recovery
	./test_on_target

clean:
	rm -f $(ALL_TESTS)

.PHONY: all run clean test_s1 test_s2 test_s3 test_s4 test_s5 test_mission
