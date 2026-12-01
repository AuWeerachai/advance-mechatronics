Physical control investigation, 30 November 2026

The three-position demo is NOT complete. See status.json for evidence and limits.
The faster fan-speed loop was measured on hardware. Height-control experiments
showed partial ADC-band holds but the user observed incorrect physical height.

Previous manual sweep proving the ADC reversal:
../../../../ball_results/2026-11-29/bottom_to_top_20261129_161804.csv
See the original closeup plot in tests/ball_results/2026-11-29/.

The fan is stopped; last stop check reported RPM 0, target 0, duty 0.
Next action: label ADC values at actual middle and intermediate physical heights
with the fan off. SensorScan logs raw and filtered ADC with zero fan command.
Write a position label to build/ball_scan_marker.txt during each hold.

Hardware capture command:
python3 -u tests/tune_height_pid.py --controller sensor-scan --seconds 110
Stop-only command:
python3 -u tests/tune_height_pid.py --stop
