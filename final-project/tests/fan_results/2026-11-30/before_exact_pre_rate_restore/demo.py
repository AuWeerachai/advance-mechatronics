"""Hardware demo: bottom, middle, then top; hold each for 10 seconds.

Run from the project folder: python3 tests/demo.py
Middle and top use the 80% centered-reading rule. Ctrl+C stops the fan.
This runs the host controller against the already-flashed motion bench.
"""
from pathlib import Path
import os
import sys

project = Path(__file__).resolve().parents[1]
os.chdir(project)
arguments = ['--kp', '2', '--ki', '0.8', '--kd', '2.0', '--hover-rpm', '3950', '--targets', 'bottom', 'middle', 'top', '--seconds', '110', '--hold-seconds', '10', '--control-interval', '0.02', '--median-samples', '1', '--derivative-filter', '0.03', '--integral-limit', '500', '--launch-integral-limit', '500', '--launch-punch-rpm', '5600', '--next-gains', '3', '1.0', '0.8', '3950', '--top-gains', '0.6', '0.1', '2.0', '4250', '--top-hold-gains', '0.8', '0.4', '0.35', '4150', '--aware-dip', '--center-targets', 'middle', 'top', '--center-tolerance-adc', '25', '--center-hold-fraction', '0.8', '--center-boost-rpm', '0', '--middle-target-adc', '2390', '--catch-bottom-adc', '1500', '--middle-integral-limit', '150', '--repair-approach']
# Replace this process so the controller receives Ctrl+C and verifies fan stop.
os.execv(sys.executable, [sys.executable, "-u", str(project / "tests/tune_height_pid.py"), *arguments])
