from pathlib import Path
import subprocess
import tempfile
import sys

root = Path(__file__).resolve().parents[1]
flags = ["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fno-pie", "-no-pie",
         "-Wno-int-to-pointer-cast", "-Wno-pointer-to-int-cast",
         "-Isrc", "-Ihardware", "-Ihardware-edited"]
with tempfile.TemporaryDirectory(prefix="game-tests-") as folder:
    folder = Path(folder)
    def run(args):
        subprocess.run(args, cwd=root, check=True)
    run(flags + ["tests/check_fan_control.c", "src/fan_control.c", "-o", str(folder / "fan")])
    run([str(folder / "fan")])
    run([sys.executable, "tests/check_tune_motor.py"])
    run(flags + ["-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections",
                 "tests/check_motor_position.c", "src/motor_position.c", "-o", str(folder / "motor_position")])
    run([str(folder / "motor_position")])
    run(flags + ["-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections",
                 "tests/check_target_led_test.c", "src/sensors.c", "src/ball_calibration.c", "-o", str(folder / "target_led")])
    run([str(folder / "target_led")])
    run(flags + ["tests/check_framework.c", "src/game_framework.c", "-o", str(folder / "framework")])
    run([str(folder / "framework")])
    run(flags + ["tests/check_serial.c", "src/serial.c", "-o", str(folder / "serial")])
    run([str(folder / "serial")])
    game = ["tests/check_logic.c", "src/ball_height_control.c", "src/fan_control.c", "src/game_events.c",
            "src/game_framework.c", "src/game_services.c", "src/game_stateMachine.c", "src/sounds.c", "src/serial.c"]
    # Test-only geometry. These values are not written into production firmware.
    geometry = ["-DTARGET_LED_1_DISTANCE_CM=30", "-DTARGET_LED_2_DISTANCE_CM=45", "-DTARGET_LED_3_DISTANCE_CM=60"]
    for name, config in [("default", []), ("configurable", ["-DTARGET_ROUND_COUNT=2",
                         "-DTARGET_REPOSITION_US=30000000", "-DTARGET_HOLD_US=1000000", "-DPUMPS_PER_AIR_LED=5", "-DSTART_BUTTON_DEBOUNCE_US=50000"])]:
        run(flags + geometry + config + game + ["-o", str(folder / name)])
        run([str(folder / name)])
        # Test private target helpers in the state-machine file; discard unrelated functions.
        run(flags + ["-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections"] + geometry + config + ["tests/check_targets.c", "-o", str(folder / "targets")])
        run([str(folder / "targets")])
    # Feed raw ADC traces through the real calibration, events and state machines.
    run(flags + ["-DFAN_TACH_CONNECTED=0", "tests/check_sensor_noise.c", "src/ball_height_control.c", "src/sensors.c", "src/ball_calibration.c", "src/game_events.c",
                 "src/game_framework.c", "src/game_services.c", "src/game_stateMachine.c", "src/sounds.c", "src/serial.c",
                 "src/fan_control.c", "-o", str(folder / "noise")])
    run([str(folder / "noise")])
    for connected in [0, 1]:
        run(flags + [f"-DFAN_TACH_CONNECTED={connected}", "tests/check_tachometer.c", "src/sensors.c", "src/ball_calibration.c",
                     "hardware-edited/stm32f446xx_interruptcontroller_mort.c",
                     "-o", str(folder / "tach")])
        run([str(folder / "tach")])
    # Replace the physical wait; the ADC test checks the requested startup delay.
    run(flags + ["-DdelayMicroseconds=hardwareDelayMicroseconds", "-c",
                 "hardware-edited/stm32f446xx_timer_mort.c", "-o", str(folder / "timer.o")])
    run(flags + ["-DFAN_TACH_CONNECTED=0", "tests/check_registers.c", "src/sensors.c", "src/ball_calibration.c", "src/ball_height_control.c", "src/motor.c", "src/fan_control.c", "src/led.c",
                 "hardware-edited/stm32f446xx_gpio_mort.c",
                 "hardware-edited/stm32f446xx_adc_mort.c",
                 "hardware-edited/stm32f446xx_dma_controller_mort.c",
                 str(folder / "timer.o"), "-o", str(folder / "registers")])
    run([str(folder / "registers")])
