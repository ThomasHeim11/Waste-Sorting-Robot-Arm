"""
Print the tables of the report from the result files in results/.

Tuning: one run per setting, so the mean over its objects. Main experiment: the mean and the
standard deviation over the ten runs of each belt.
"""

import csv
from pathlib import Path
import statistics as st

RESULTS = Path(__file__).resolve().parent.parent / 'results'
# Ten runs per belt in the main experiment: seeds 2 to 11.
SEEDS = range(2, 12)


def read(path):
    """Return the rows of one CSV file."""
    with open(path) as f:
        return list(csv.DictReader(f))


def run_metrics(path):
    """Return sort success (%), sorted per minute, grip accuracy (mm) and time per pick (s)."""
    rows = read(path)
    in_bin = sum(r['correct_bin'] == '1' for r in rows)
    # Sorted per minute: the objects in their bin over the run's simulation time.
    span = sum(float(r['time_per_object_s']) for r in rows if r['time_per_object_s'])
    # Grip accuracy and time per pick: over the objects the arm gripped.
    grips = [float(r['grip_error_mm']) for r in rows if r['grip_error_mm']]
    picks = [float(r['cycle_time_s']) for r in rows if r['grip_error_mm'] and r['cycle_time_s']]
    return 100 * in_bin / len(rows), in_bin * 60 / span, st.mean(grips), st.mean(picks)


def camera_metrics(path):
    """Return the mean position error (mm) and lag (ms) over all detections of a run."""
    rows = read(path)
    errors = [float(r['error_mm']) for r in rows if r['error_mm']]
    lags = [float(r['lag_ms']) for r in rows if r['lag_ms']]
    return st.mean(errors), st.mean(lags)


def tuning_table(title, settings, camera=False):
    """Print one tuning table: one run per setting, so the mean over its objects."""
    print(f'\n{title}')
    head = f"{'Setting':<12}{'Success %':>10}{'Per min':>9}{'Grip mm':>9}{'Pick s':>8}"
    print(head + (f"{'Pos. mm':>9}{'Lag ms':>8}" if camera else ''))
    for label, name in settings:
        success, per_min, grip, pick = run_metrics(RESULTS / 'tuning' / f'{name}.csv')
        line = f'{label:<12}{success:>10.1f}{per_min:>9.2f}{grip:>9.1f}{pick:>8.2f}'
        if camera:
            pos, lag = camera_metrics(RESULTS / 'tuning' / f'{name}_camera.csv')
            line += f'{pos:>9.1f}{lag:>8.0f}'
        print(line)


def gap_table():
    """Print the moving belt table: sort success (%) and sorted per minute per speed and gap."""
    print('\nTable VII: moving belt speed and time between objects (success %, per min)')
    print(f"{'Speed':<7}" + ''.join(f'{g + " s":>16}' for g in ('5', '4.5', '4', '3.5')))
    for speed in ('0.2', '0.4', '0.6'):
        cells = []
        for gap in ('5', '4.5', '4', '3.5'):
            success, per_min, _, _ = run_metrics(
                RESULTS / 'tuning' / f't5b_gap{gap}_{speed}_s1.csv')
            cells.append(f'{success:>8.1f}{per_min:>8.2f}')
        print(f'{speed:<7}' + ''.join(cells))


def lost(path):
    """Return how many objects of a run were dropped and how many came too late."""
    rows = [r for r in read(path) if r['correct_bin'] != '1']
    return (sum(r['reason'] == 'dropped' for r in rows),
            sum(r['reason'] == 'too late' for r in rows))


def main_table():
    """Print the main experiment table: the mean and SD over the ten runs of each belt."""
    print('\nTable VIII: main experiment (mean ± SD over ten runs; dropped / too late: totals)')
    for belt, prefix in (('Moving', 'main10_mb_0.4'), ('Stop-and-go', 'main640e_sg_1.6')):
        paths = [RESULTS / 'main' / f'{prefix}_s{s}.csv' for s in SEEDS]
        cols = list(zip(*(run_metrics(p) for p in paths)))
        text = '  '.join(f'{st.mean(c):.2f} ± {st.stdev(c):.2f}' for c in cols)
        # Dropped and too late: counts, so the totals over all runs, not a mean.
        dropped, late = (sum(c) for c in zip(*(lost(p) for p in paths)))
        print(f'{belt:<12}{text}  {dropped} / {late}'
              '   (success %, per min, grip mm, pick s, dropped / too late)')


if __name__ == '__main__':
    tuning_table('Table III: Kp', [
        ('Kp 0.6', 't1c_kp0.6_0.6_s1'), ('Kp 0.8', 't1c_kp0.8_0.6_s1'),
        ('Kp 1.0', 't1c_kp1.0_0.6_s1')])
    tuning_table('Table IV: frame rate', [
        ('5 Hz', 't2c_fps5_0.6_s1'), ('10 Hz', 't1c_kp1.0_0.6_s1'),
        ('15 Hz', 't2c_fps15_0.6_s1'), ('30 Hz', 't2c_fps30_0.6_s1')], camera=True)
    tuning_table('Table V: image size', [
        ('320x240', 't3c_res320_0.6_s1'), ('640x480', 't1c_kp1.0_0.6_s1'),
        ('960x720', 't3c_res960_0.6_s1'), ('1280x960', 't3c_res1280_0.6_s1')], camera=True)
    tuning_table('Table VI: stop-and-go belt speed', [
        (f'{v} m/s', f't4e_sg_{v}_s1') for v in ('0.4', '1.0', '1.3', '1.6')])
    gap_table()
    main_table()
