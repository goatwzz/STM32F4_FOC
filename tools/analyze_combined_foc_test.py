"""Summarize the recorded open-loop/70 RPM comparison without changing firmware."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from scipy.signal import welch
from analyze_outer_speed import process


def foc_rows(path):
    rows = []
    for line in path.read_text(encoding='utf-8-sig').splitlines():
        if not line.startswith('foc:'):
            continue
        try:
            row = [int(x) for x in line[4:].split(',')]
        except ValueError:
            continue
        if len(row) == 26:
            rows.append(row)
    return np.array(rows, dtype=np.int64)


def openloop_summary(rows):
    # This experiment contains one open-loop segment. Do not silently combine
    # multiple starts into one duration or imply a recorded open-loop setpoint.
    indices = np.flatnonzero((rows[:, 1] == 3) & (rows[:, 21] > 0))
    if not len(indices) or np.any(np.diff(indices) != 1):
        raise ValueError('Expected one contiguous open-loop segment.')
    run = rows[indices]
    t = np.mod(run[:, 16]-run[0, 16], 2**32)*8398/168e6
    steady = run[t >= 2.]
    return {'records': len(run), 'observed_span_s': float(t[-1]),
        'excluded_startup_s': 2., 'analysis_records': len(steady),
        'target_rpm_from_test_instruction': 35., 'target_recorded_in_telemetry': False,
        'stop_observed_after_segment': bool(len(rows) > indices[-1]+1 and rows[indices[-1]+1, 21] == 0),
        'motors': [{'motor': m+1, 'display_mean_rpm': float(np.mean(steady[:, 2+m])),
            'display_std_rpm': float(np.std(steady[:, 2+m])),
            'display_min_rpm': int(min(steady[:, 2+m])), 'display_max_rpm': int(max(steady[:, 2+m]))}
            for m in range(2)]}


def sweep_current_fit(rows):
    align = rows[rows[:, 0] == 1]
    if not len(align):
        raise ValueError('No alignment records.')
    t = np.mod(align[:, 16]-align[0, 16], 2**32)*8398/168e6
    select = (t >= 1.1) & (t <= 5.1)  # strictly inside the 0.9..5.4 s sweep
    t, align = t[select], align[select]
    design = np.column_stack((np.ones(len(t)), np.cos(math.tau*t/1.5), np.sin(math.tau*t/1.5)))
    result = []
    for motor in range(2):
        # foc tail is MAPPED, display-filtered M1A/M1B/M2A/M2B, not PA0..PA3.
        measured = align[:, 22+2*motor:24+2*motor]
        coef = np.linalg.lstsq(design, measured, rcond=None)[0]
        amp = np.hypot(coef[1], coef[2])
        phase = np.arctan2(coef[2], coef[1])*180/math.pi
        residual = measured-design@coef
        result.append({'motor': motor+1, 'records': len(t),
            'current_field_order': ['mapped A', 'mapped B'],
            'amplitude_ma': amp.tolist(), 'amplitude_ratio_b_over_a': float(amp[1]/amp[0]),
            'b_relative_phase_deg': float((phase[1]-phase[0]+180) % 360-180),
            'phase_convention': 'I = offset + a*cos(wt) + b*sin(wt); atan2(b,a)',
            'fit_r_squared': (1-np.var(residual, axis=0)/np.var(measured, axis=0)).tolist()})
    return result


def phase_frequency(groups, target):
    output = []
    for motor, (a, t) in enumerate(groups, 1):
        rpm = a[:, 12]*60/(math.tau*1000)
        angle = np.unwrap(a[:, 11]/1000)
        dt = np.mean(np.diff(t))
        frequencies, density = welch(rpm, fs=1/dt, nperseg=len(rpm))
        keep = (frequencies >= 2) & (frequencies <= 80)
        f, power = frequencies[keep], density[keep]
        peaks = np.argsort(power)[-4:][::-1]
        harmonics = []
        for order in (1, 2, 6):
            design = np.column_stack((np.ones(len(angle)), np.sin(order*angle), np.cos(order*angle)))
            coef = np.linalg.lstsq(design, rpm, rcond=None)[0]
            train = np.arange(len(rpm)) < len(rpm)//2
            trained = np.linalg.lstsq(design[train], rpm[train], rcond=None)[0]
            heldout_error = rpm[~train]-design[~train]@trained
            heldout_denominator = np.sum((rpm[~train]-np.mean(rpm[~train]))**2)
            harmonics.append({'electrical_angle_order': order,
                'fit_r_squared': float(1-np.var(rpm-design@coef)/np.var(rpm)),
                'heldout_r_squared': float(1-np.sum(heldout_error**2)/heldout_denominator),
                'amplitude_rpm': float(np.hypot(coef[1], coef[2]))})
        output.append({'motor': motor, 'target_rpm': target,
            'frequency_resolution_hz': float(1/(len(rpm)*dt)),
            'twice_electrical_frequency_hz_from_target': target/60*7*2,
            'top_frequencies_hz': f[peaks].tolist(), 'harmonics': harmonics})
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--reference35', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    current, groups = process(args.capture)
    reference, old_groups = process(args.reference35)
    rows = foc_rows(args.capture)
    report = {'capture': current['source'], 'capture_sha256': current['source_sha256'],
        'reference_capture': reference['source'], 'reference_sha256': reference['source_sha256'],
        'analysis_script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        'openloop': openloop_summary(rows), 'closedloop': current['performance'],
        'alignment_display_current_fit': sweep_current_fit(rows),
        'phase_frequency_reference': phase_frequency(old_groups, reference['recorded_requested_rpm'][0]),
        'phase_frequency_current': phase_frequency(groups, current['recorded_requested_rpm'][0]),
        'limitations': ['Open-loop integer display velocity differs from control feedback.',
            'The angle and velocity share one encoder; phase correlation cannot distinguish torque ripple from sensor errors.',
            'Only ~1.02 seconds of fast data is retained. Both speed-dependent and near-fixed-frequency components exist.',
            'Mapped display-filtered sweep currents cannot independently identify amplifier gains versus winding imbalance.']}
    args.output.write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    assert report['openloop']['stop_observed_after_segment']
    assert all(m['trace']['complete'] for m in current['motors'])
    print('Saved', args.output, 'open-loop span', report['openloop']['observed_span_s'],
          'closed-loop target', current['recorded_requested_rpm'])
    for item in report['phase_frequency_current']:
        print('Motor', item['motor'], 'peaks Hz', item['top_frequencies_hz'],
              'second-harmonic fit', item['harmonics'][1])


if __name__ == '__main__':
    main()
