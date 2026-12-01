Fan bench results, 2026-11-29
Sanyo Denki 9GA0812P4G0011; external 12 V; shared ground.
PWM: PE9 on CN12, open-drain, 25 kHz.
Yellow tach: PD12 on CN12, internal 3.3 V pull-up, 2 pulses/revolution.

Open-loop sweep: PWM 10% -> 0 RPM, 20% -> 600, 30% -> 1800,
50% -> 3660, 70% -> 5100, 100% -> approximately 6400 RPM.
The first PI trial overshot the 3200 RPM request to 5400 RPM.

Final recorded PID trial: pid_steps_20261129_230852.csv.
This trial followed the user's confirmation that the loose 5 V connection
was secured. Earlier runs with disconnected/loose power are not used for
startup timing. The connection was not independently measured by software.

Target 3200: peak 3240 RPM; settled within +/-5% in approximately 4.0 s.
Target 5120: peak 5220 RPM; settled within +/-5% in approximately 1.8 s.
Target 1280: minimum after descending 1140 RPM; settled within +/-5% in
approximately 10.9 s. This large downward step still needs improvement.
Final command and measured speed: 0% PWM and 0 RPM. Serial port released.
Timing is based on host receipt of serial telemetry at approximately 0.5 s
intervals. Tach resolution is 60 RPM at a 0.5 s counting interval.

Current gains (duty units out of 1000): Kp = 1/200, Ki = 0.08 per second,
Kd = 1/50 seconds. D acts on measured speed. I pauses during rapid speed
changes and for 1 s following a target change of at least 320 RPM.
The initial PWM estimate uses the measured curve in src/config_output.h.
With no tach pulses, the initial PWM estimate is held rather than increasing
I. Firmware cannot distinguish an unpowered fan from a disconnected tach.

Hand control: 20 cm or missing input -> OFF; 70 cm -> 6400 RPM.
Intermediate distance maps linearly to requested RPM. A nonzero request
below 600 RPM is raised to the minimum running request. Air level limits
the speed request. PWM is then adjusted from measured RPM.

Build: make fan-speed-test. Flashed program: tests/fan_speed_test.c.
Serial at 115200: digits 0-9 request 0-90% of max RPM, f requests max RPM,
h enables hand-distance control with full air available, x stops.
The full game uses the same controller through FAN_RPM_READY events.
The full game with fan feedback has passed local tests but was not run
on hardware in this session. No commit or push performed.
