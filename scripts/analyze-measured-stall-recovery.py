"""Replay published Maule stall trials as an offline AeroLab benchmark."""

import argparse
from dataclasses import dataclass
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import zipfile

import numpy as np


SOURCE = 'https://doi.org/10.5281/zenodo.13831092'
LIMITS = {
    'alpha_deg': [-4, 8],
    'minimum_entry_airspeed_fraction': 0.90,
    'maximum_abs_bank_deg': 15,
    'maximum_abs_body_rate_deg_s': 20,
    'hold_s': 0.50,
    'maximum_sample_gap_s': 0.10,
}
DEPARTURE_CASE = 'NO_Coverts_flight_1_stall_06_start_383.csv'
RETURN_CASE = 'YES_Coverts_flight_2_stall_04_start_380.csv'


@dataclass
class Trial:
    filename: str
    digest: str
    flight_time: np.ndarray
    airspeed: np.ndarray
    alpha: np.ndarray
    roll: np.ndarray
    pitch: np.ndarray
    body_rates: np.ndarray

    @classmethod
    def read(cls, filename, contents):
        columns = np.genfromtxt(BytesIO(contents), delimiter=',', names=True, ndmin=1)
        time = columns['time_s']
        if time.size < 2 or not np.isfinite(time).all() or np.any(np.diff(time) <= 0):
            raise ValueError(f'Invalid flight clock in {filename}')
        speed = columns['airspeed_mps']
        attitude = np.rad2deg([columns[field] for field in ('alpha_rad', 'roll_rad', 'pitch_rad')])
        rates = np.rad2deg([columns[field] for field in ('p_radps', 'q_radps', 'r_radps')])
        if not all(np.isfinite(values).all() for values in (speed, attitude, rates)) or speed[0] <= 0:
            raise ValueError(f'Invalid flight telemetry in {filename}')
        return cls(filename, sha256(contents).hexdigest(), time, speed, *attitude, rates)

    @property
    def time(self):
        return self.flight_time - self.flight_time[0]

    def sample(self, index):
        return {
            'elapsed_s': float(self.time[index]),
            'flight_time_s': float(self.flight_time[index]),
            'estimated_alpha_deg': float(self.alpha[index]),
            'airspeed_mps': float(self.airspeed[index]),
            'bank_deg': float(self.roll[index]),
            'pitch_deg': float(self.pitch[index]),
            'body_rates_deg_s': self.body_rates[:, index].tolist(),
        }


def load_trials(source):
    if source.is_dir():
        return [Trial.read(p.name, p.read_bytes()) for p in sorted(source.glob('*.csv'))]
    with zipfile.ZipFile(source) as archive:
        names = sorted(name for name in archive.namelist()
                       if name.startswith('PaperRepo/FlightTestData/') and name.endswith('.csv'))
        return [Trial.read(Path(name).name, archive.read(name)) for name in names]


def first_held_window(time, eligible, start_index):
    """Use recorded timestamps and restart the hold after any missing interval."""
    start = None
    for index in range(start_index, len(time)):
        if not eligible[index]:
            start = None
            continue
        if start is None or time[index] - time[index - 1] > LIMITS['maximum_sample_gap_s']:
            start = index
        if time[index] - time[start] >= LIMITS['hold_s']:
            return start, index
    return None


def analyze(trial):
    low_alpha, high_alpha = LIMITS['alpha_deg']
    high = np.flatnonzero(trial.alpha > high_alpha)
    peak = int(np.argmax(trial.alpha))
    time = trial.time
    min_speed = LIMITS['minimum_entry_airspeed_fraction'] * trial.airspeed[0]
    eligible = (
        (trial.alpha >= low_alpha) & (trial.alpha <= high_alpha)
        & (trial.airspeed >= min_speed) & (np.abs(trial.roll) <= LIMITS['maximum_abs_bank_deg'])
        & (np.max(np.abs(trial.body_rates), axis=0) <= LIMITS['maximum_abs_body_rate_deg_s'])
    )
    angle_only = np.flatnonzero(trial.alpha[peak + 1:] <= high_alpha) + peak + 1
    held = first_held_window(time, eligible, peak + 1) if high.size else None
    return {
        'file': trial.filename,
        'sha256': trial.digest,
        'has_covert_flaps': trial.filename.startswith('YES_'),
        'sample_count': int(time.size),
        'duration_s': float(time[-1]),
        'largest_sample_gap_s': float(np.diff(time).max()),
        'entry': trial.sample(0),
        'first_above_8_deg': trial.sample(high[0]) if high.size else None,
        'peak_estimated_alpha': trial.sample(peak),
        'minimum_airspeed': trial.sample(np.argmin(trial.airspeed)),
        'maximum_abs_bank': trial.sample(np.argmax(np.abs(trial.roll))),
        'first_post_peak_alpha_at_or_below_8_deg': trial.sample(angle_only[0]) if angle_only.size else None,
        'observed_benchmark_return': None if held is None else {
            'start': trial.sample(held[0]),
            'confirmed': trial.sample(held[1]),
            'start_after_peak_s': float(time[held[0]] - time[peak]),
        },
        'last': trial.sample(-1),
    }


def plot(destination, trials, results):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 2, figsize=(10, 7.5), sharex='col', layout='constrained')
    fig.suptitle('What a real stall looks like in the flight log', fontsize=17, fontweight='bold')
    comparisons = [(DEPARTURE_CASE, 'Baseline · roll departure', '#a43b34'),
                   (RETURN_CASE, 'With covert flaps · observed return', '#16706a')]
    labels = ('Estimated angle of attack (°)', 'Filtered airspeed (m/s)', 'Bank angle (°)')
    for column, (case, title, color) in enumerate(comparisons):
        trial = trials[case]
        result = results[case]
        crossing = result['first_post_peak_alpha_at_or_below_8_deg']['elapsed_s']
        peak = result['peak_estimated_alpha']['elapsed_s']
        held = result['observed_benchmark_return']
        axes[0, column].set_title(title, loc='left', fontsize=12, fontweight='bold')
        for row, series in enumerate((trial.alpha, trial.airspeed, trial.roll)):
            ax = axes[row, column]
            if held:
                ax.axvspan(held['start']['elapsed_s'], held['confirmed']['elapsed_s'],
                           color='#ace1cd', alpha=0.55, linewidth=0)
            ax.axvline(peak, color='#6b7280', linestyle=':', linewidth=1)
            ax.axvline(crossing, color=color, linestyle='--', linewidth=1)
            ax.plot(trial.time, series, color=color, linewidth=1.8)
            ax.grid(axis='y', color='#e3e7eb', linewidth=0.7)
            ax.spines[['top', 'right']].set_visible(False)
            if column == 0:
                ax.set_ylabel(labels[row], fontsize=9)
            ax.set_ylim(((-15, 69), (5.7, 10.7), (-112, 22))[row])
        axes[0, column].axhline(8, color='#64748b', linewidth=0.8, linestyle='--')
        axes[1, column].axhline(0.9 * trial.airspeed[0], color='#64748b', linewidth=0.8, linestyle='--')
        axes[2, column].axhline(0, color='#64748b', linewidth=0.8)
        axes[2, column].set_xlabel('Seconds since the first sample in this trial')
    axes[0, 0].text(0.08, 9.5, 'AeroLab +8° table limit', fontsize=8, color='#475569')
    axes[2, 0].text(0.07, -98, 'Bank ≈ −98° as angle falls below +8°', fontsize=8, color='#a43b34')
    axes[2, 1].text(0.35, -98, 'Green = return criteria held for 0.50 s', fontsize=8, color='#16706a')
    fig.supxlabel('Princeton Maule flight tests · Sedky et al. (2024) · doi:10.5281/zenodo.13831092',
                  fontsize=9, color='#475569')
    fig.savefig(destination, dpi=160, facecolor='white')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='Publisher ZIP or extracted PaperRepo/FlightTestData directory')
    parser.add_argument('output', type=Path, help='Output JSON file')
    parser.add_argument('--plot', type=Path, help='Optional PNG of the two example trials')
    args = parser.parse_args()
    trials = {trial.filename: trial for trial in load_trials(args.source)}
    if sum(name.startswith('NO_') for name in trials) != 7 or sum(name.startswith('YES_') for name in trials) != 12:
        parser.error('expected the 7 baseline and 12 covert-flap trials from the publisher')
    results = {name: analyze(trial) for name, trial in trials.items()}
    document = {
        'source': SOURCE,
        'aircraft': 'Princeton uncrewed Maule, baseline and covert-flap configurations',
        'nominal_rate_hz': 20,
        'benchmark_limits': LIMITS,
        'observed_return_count': sum(result['observed_benchmark_return'] is not None for result in results.values()),
        'trials': list(results.values()),
    }
    args.output.write_text(json.dumps(document, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    if args.plot:
        plot(args.plot, trials, results)


if __name__ == '__main__':
    main()
