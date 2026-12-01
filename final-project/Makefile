# Makefile

# Toolchain definitions
CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy

# Hardware architecture flags specific to the Nucleo-F446ZE
MCU_FLAGS = -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16

# Compilation flags
# Look for headers in the root, application, and both hardware folders.
CFLAGS  = $(MCU_FLAGS) -O0 -g -Wall -ffreestanding -I. -Isrc -Ihardware -Ihardware-edited

# Linker flags
LDFLAGS = -T linker.ld -nostdlib

# Explicitly list all your C source files, including their subfolder paths
C_SOURCES = src/main.c \
			src/game_events.c \
			src/game_framework.c \
			src/game_services.c \
			src/game_stateMachine.c \
			src/serial.c \
			src/sensors.c \
			src/ball_calibration.c \
			src/ball_height_control.c \
			src/motor_position.c \
			src/motor.c \
			src/led.c \
			src/fan_control.c \
			src/speaker.c \
			src/sounds.c \
			hardware/stm32f446xx_system_mort.c \
			hardware-edited/stm32f446xx_gpio_mort.c \
			hardware/stm32f446xx_rcc_mort.c \
			hardware-edited/stm32f446xx_timer_mort.c \
			hardware/stm32f446xx_usart3_mort.c \
			hardware-edited/stm32f446xx_dma_controller_mort.c \
			hardware-edited/stm32f446xx_adc_mort.c \
			hardware-edited/stm32f446xx_interruptcontroller_mort.c

# Your assembly startup file
S_SOURCES = hardware/startup_stm32f4xx.s

# Convert source file names into object file names (.o)
# The "patsubst" magic ensures objects mirror the source paths cleanly
OBJECTS = $(addprefix build/,$(C_SOURCES:.c=.o) $(S_SOURCES:.s=.o))
HEADERS = $(wildcard *.h src/*.h hardware/*.h hardware-edited/*.h)

.PHONY: all clean air-led-test clock-start-test motor-test motor-position-test button-test ball-sensor-test target-led-test fan-test fan-speed-test ball-fan-test

# Default target rule
all: build/main.bin

.PHONY: analog-scan
analog-scan: build/analog_scan.bin

build/analog_scan.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/analog_scan.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/analog_scan.o -o $@

build/analog_scan.bin: build/analog_scan.elf
	$(OBJCOPY) -O binary $< $@

.PHONY: win-tune-test
win-tune-test: build/win_tune_test.bin

build/win_tune_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/win_tune_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/win_tune_test.o -o $@

build/win_tune_test.bin: build/win_tune_test.elf
	$(OBJCOPY) -O binary $< $@

.PHONY: hand-calibration-test
hand-calibration-test: build/hand_calibration_test.bin

build/hand_calibration_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/hand_calibration_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/hand_calibration_test.o -o $@

build/hand_calibration_test.bin: build/hand_calibration_test.elf
	$(OBJCOPY) -O binary $< $@

.PHONY: speaker-test
speaker-test: build/speaker_test.bin

build/speaker_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/speaker_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/speaker_test.o -o $@

build/speaker_test.bin: build/speaker_test.elf
	$(OBJCOPY) -O binary $< $@

.PHONY: motion-bench
motion-bench: build/motion_bench.bin

build/motion_bench.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/motion_bench.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/motion_bench.o -o $@

build/motion_bench.bin: build/motion_bench.elf
	$(OBJCOPY) -O binary $< $@

air-led-test: build/air_led_test.bin

build/air_led_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/air_led_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/air_led_test.o -o $@

build/air_led_test.bin: build/air_led_test.elf
	$(OBJCOPY) -O binary $< $@

clock-start-test: build/clock_start_test.bin

build/clock_start_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/clock_start_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/clock_start_test.o -o $@

build/clock_start_test.bin: build/clock_start_test.elf
	$(OBJCOPY) -O binary $< $@

motor-test: build/motor_test.bin

build/motor_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/motor_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/motor_test.o -o $@

build/motor_test.bin: build/motor_test.elf
	$(OBJCOPY) -O binary $< $@

POSITION_TEST_OBJECTS = build/tests/motor_position_test.o build/src/motor.o build/src/led.o build/src/serial.o \
	build/hardware/stm32f446xx_system_mort.o build/hardware/stm32f446xx_rcc_mort.o \
	build/hardware/stm32f446xx_usart3_mort.o build/hardware/startup_stm32f4xx.o \
	build/hardware-edited/stm32f446xx_gpio_mort.o build/hardware-edited/stm32f446xx_timer_mort.o

motor-position-test: build/motor_position_test.bin

fan-test: build/fan_test.bin

fan-speed-test: build/fan_speed_test.bin

ball-fan-test: build/ball_fan_test.bin

build/tests/ball_fan_test.o: tests/ball_fan_test.h

build/ball_fan_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/ball_fan_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/ball_fan_test.o -o $@

build/ball_fan_test.bin: build/ball_fan_test.elf
	$(OBJCOPY) -O binary $< $@

build/fan_speed_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/fan_speed_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/fan_speed_test.o -o $@

build/fan_speed_test.bin: build/fan_speed_test.elf
	$(OBJCOPY) -O binary $< $@

build/fan_test.elf: $(filter-out build/tests/motor_position_test.o,$(POSITION_TEST_OBJECTS)) build/hardware-edited/stm32f446xx_interruptcontroller_mort.o build/tests/fan_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/tests/motor_position_test.o,$(POSITION_TEST_OBJECTS)) build/hardware-edited/stm32f446xx_interruptcontroller_mort.o build/tests/fan_test.o -o $@

build/fan_test.bin: build/fan_test.elf
	$(OBJCOPY) -O binary $< $@

button-test: build/button_test.bin

build/button_test.elf: $(filter-out build/tests/motor_position_test.o,$(POSITION_TEST_OBJECTS)) build/tests/button_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/tests/motor_position_test.o,$(POSITION_TEST_OBJECTS)) build/tests/button_test.o -o $@

build/button_test.bin: build/button_test.elf
	$(OBJCOPY) -O binary $< $@

.PHONY: lever-hand-test
lever-hand-test: build/lever_hand_test.bin

build/lever_hand_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/lever_hand_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/lever_hand_test.o -o $@

build/lever_hand_test.bin: build/lever_hand_test.elf
	$(OBJCOPY) -O binary $< $@

ball-sensor-test: build/ball_sensor_test.bin

target-led-test: build/target_led_test.bin

build/target_led_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/target_led_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/target_led_test.o -o $@

build/target_led_test.bin: build/target_led_test.elf
	$(OBJCOPY) -O binary $< $@

build/ball_sensor_test.elf: $(filter-out build/src/main.o,$(OBJECTS)) build/tests/ball_sensor_test.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter-out build/src/main.o,$(OBJECTS)) build/tests/ball_sensor_test.o -o $@

build/ball_sensor_test.bin: build/ball_sensor_test.elf
	$(OBJCOPY) -O binary $< $@

build/tests/motor_position_test.o: tests/motor_position_test.h

build/motor_position_test.elf: $(POSITION_TEST_OBJECTS) build/src/motor_position.o build/hardware-edited/stm32f446xx_interruptcontroller_mort.o linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(filter %.o,$^) -o $@

build/motor_position_test.bin: build/motor_position_test.elf
	$(OBJCOPY) -O binary $< $@

# Link all object files together into an ELF file
build/main.elf: $(OBJECTS) linker.ld
	$(CC) $(CFLAGS) $(LDFLAGS) $(OBJECTS) -o $@

# Strip debugging structures to generate the final flashable raw binary
build/main.bin: build/main.elf
	$(OBJCOPY) -O binary $< $@

# Compile C source files into object files (handles root and subfolders seamlessly)
build/%.o: %.c $(HEADERS) Makefile
	mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

# Assemble your startup file
build/%.o: %.s Makefile
	mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

# Remove generated files, leaving source files untouched.
clean:
	rm -f build/*.o build/*.elf build/*.bin build/src/*.o build/hardware/*.o build/hardware-edited/*.o
