"""Hardware demo: bottom, middle, then top; hold each for 10 seconds.

Run from the project folder: python3 tests/demo.py
Middle uses the 80% accepted-reading rule. Ctrl+C stops the fan.
This runs the host controller against the already-flashed motion bench.
"""
from pathlib import Path
import os
import sys

project = Path(__file__).resolve().parents[1]
os.chdir(project)
arguments = [
    '--kp',
    '2',
    '--ki',
    '0.8',
    '--kd',
    '0.5',
    '--hover-rpm',
    '3950',
    '--targets',
    'bottom',
    'middle',
    'top',
    '--seconds',
    '110',
    '--hold-seconds',
    '10',
    '--control-interval',
    '0.02',
    '--median-samples',
    '1',
    '--derivative-filter',
    '0.03',
    '--integral-limit',
    '500',
    '--next-gains',
    '3',
    '1.0',
    '0.8',
    '3950',
    '--top-gains',
    '0.8',
    '0.1',
    '1.5',
    '4300',
    '--top-hold-gains',
    '1.5',
    '0.5',
    '0.5',
    '4050',
    '--aware-dip',
    '--center-targets',
    'middle',
    '--center-tolerance-adc',
    '40',
    '--center-hold-fraction',
    '0.8',
    '--center-boost-rpm',
    '80',
    '--center-boost-duration',
    '0.15',
    '--middle-target-adc',
    '2415',
    '--catch-bottom-adc',
    '1500',
    '--middle-integral-limit',
    '100',

]
# Replace this process so the controller receives Ctrl+C and verifies fan stop.
os.execv(sys.executable, [sys.executable, "-u", str(project / "tests/tune_height_pid.py"), *arguments])
