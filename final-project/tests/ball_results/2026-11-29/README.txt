Ball sensor and target LED tests, 2026-11-29

161118: raw ADC with three-reading status confirmation, no raw smoothing.
161804: latest five readings, discard min/max and average the middle three;
        then three-reading status confirmation. No hysteresis.
Samples are 10 ms apart. CSV time is measured by MCU Timer 2.
Filtered replay CSV applies the new firmware filter to the earlier recording;
it is a software replay, not another physical measurement.

Confirmed target entry/exit bands, inclusive:
Top:    ADC 2500-3200, white wire, PE10 / CN12 pin 47.
Middle: ADC 2250-2450, green wire, PE12 / CN12 pin 49.
Bottom: ADC 1700-2100, blue wire, PE14 / CN12 pin 51.
Ball input A0 / PA3, also CN12 pin 37; sensor 5 V supply and common ground.
Ruler distances to ball center from sensor face: 23.9, 40.3, 56.5 cm.
ADC bands determine acceptance; displayed distance is only an estimate.

Both sweeps continued above the top target into the too-close sensor region.
The user confirmed the ball remained at the top after the ADC peak and fall.
That post-peak response is not evidence of actual downward movement.
The pre-peak smaller dip is separate: it occurs during normal upward travel.
The user accepts occasional middle-band recognition below the top target.
The latest smoothing suppresses the pre-peak OFF/ON flash in the earlier
trace replay; it cannot resolve the sustained too-close ambiguity.

Current implementation:
Shared smoothing/filter in src/sensors.c; values in src/config_sensor.h.
Game event values carry confirmed target numbers, not ball distance.
The reposition deadline and accumulated holding time use that same status.
Four-second holding phase requires at least 3.2 seconds of confirmed match.
Full game builds and simulations pass; full gameplay is not hardware-tested.
The board remains on target-led-test, not full game.
Serial t enables 10 ms CSV, v returns to normal 200 ms text.
Latest CSV fields: B,time_us,raw_adc,top,middle,bottom,filtered_adc.
Logger: tests/log_ball.py; raw CSV and plots archived beside this file.

Other session results:
External start button tested on D2 / PF15 to GND, active LOW, 30 ms debounce.
Button test works; full-game physical-button input still needs integration.
LED unwanted glow during motor operation stopped after connecting the LED
emitter-ground bus to Nucleo GND.
Fan/tach hardware test and speaker work remain for later.
