"""Plot a recorded hover sequence. Run with python3 -s on this workstation."""
import csv
import json
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def plot(path):
    rows = list(csv.DictReader(path.open()))
    result = json.loads(path.with_suffix('.json').read_text())
    time = [float(row['elapsed_s']) for row in rows]
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    colors = {'bottom': '#2b8cbe', 'middle': '#e69f00', 'top': '#009e73'}
    bands = {'bottom': (1700, 2100), 'middle': (2250, 2450), 'top': (2500, 3200)}
    centers = {'bottom': 1950, 'middle': 2380, 'top': 2915}
    for name, (low, high) in bands.items():
        axes[0].axhspan(low, high, color=colors[name], alpha=.12, label=name+' accepted band')
    axes[0].plot(time, [int(row['ball_adc']) for row in rows], color='black', lw=1, label='Filtered ball ADC')
    axes[0].step(time, [centers[row['target']] for row in rows], where='post', color='#a00000', ls='--', label='Selected target center')
    axes[0].set_ylabel('Ball ADC (higher = closer*)')
    axes[0].legend(loc='upper left', ncol=3, fontsize=8)
    axes[1].plot(time, [int(row['request_rpm']) for row in rows], label='Requested RPM', lw=1)
    axes[1].plot(time, [int(row['measured_rpm']) for row in rows], label='Measured RPM', lw=1)
    axes[1].set_ylabel('Fan RPM')
    axes[1].legend(loc='upper right')
    axes[2].plot(time, [float(row['continuous_hold_s']) for row in rows], color='#333333', label='Continuous hold')
    axes[2].axhline(5, color='green', ls='--', label='5-second requirement')
    for hold in result['results']:
        if 'end_time_s' not in hold:
            continue
        end = hold['end_time_s']
        for ax in axes:
            ax.axvspan(end-hold['continuous_hold_s'], end, color=colors[hold['target']], alpha=.15)
        axes[2].annotate(hold['target']+' passed', (end, 5), xytext=(-60, 8), textcoords='offset points', fontsize=9)
    axes[2].set_ylabel('Hold time (s)')
    axes[2].set_xlabel('Elapsed time (s)')
    axes[2].set_ylim(-.1, 6)
    for ax in axes:
        ax.grid(alpha=.2)
    fig.suptitle(path.stem+' — '+result['outcome'])
    fig.text(.08, .015, '*Sharp conversion is ambiguous near the close-range limit; ADC bands determine acceptance.', fontsize=9)
    fig.tight_layout(rect=(0, .04, 1, .97))
    for suffix in ['.png', '.pdf']:
        fig.savefig(path.with_suffix(suffix), dpi=160)
    plt.close(fig)
    print(path.with_suffix('.png'))


if __name__ == '__main__':
    plot(Path(sys.argv[1]))
