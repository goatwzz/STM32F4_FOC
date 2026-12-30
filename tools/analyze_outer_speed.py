"""Analyze recorded outer-loop signals and replay only the Iq rate limiter.

Replay holds recorded PI requests fixed. It is not a closed-loop prediction.
The optional friction sweep is a sensitivity example, not an identified motor.
"""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import numpy as np
from analyze_uart_capture import analyze, recorded_speed_target
from analyze_speed_run import summarize


def replay(request_a, initial_a, times, rate):
    output = np.empty(len(request_a))
    output[0] = initial_a
    for n in range(1, len(output)):
        step = rate * (times[n] - times[n-1])
        output[n] = output[n-1] + np.clip(request_a[n]-output[n-1], -step, step)
    return output


def friction_example(rate, static_a, kinetic_a, stribeck_speed, kp=.003):
    # Representative assumptions: nominal user inertia/flux, 1 ms current
    # response, encoder quantization, 1 ms LPF updates and actual 5 ms PI.
    dt, target = .0005, 35*math.tau/60
    v = position = filtered = command = integral = current = output = previous = 0.
    late = []
    for n in range(20000):
        if n % 2 == 0:
            raw = round(position*16384/math.tau)*math.tau/16384
            velocity = (raw-previous)/.001
            previous = raw
            filtered += (velocity-filtered)/11
        if n % 10 == 0:
            command += max(-.05, min(.05, target-command))
            error = command-filtered
            candidate = max(-.1, min(.1, integral+.015*error*.005))
            u = kp*error+candidate
            if abs(u) <= .1 or u*error < 0:
                integral = candidate
            request = max(-.1, min(.1, kp*error+integral))
            output += max(-rate*.005, min(rate*.005, request-output))
        current += (output-current)*dt/.001
        torque = .03675*current
        friction = .03675*(kinetic_a+(static_a-kinetic_a)*math.exp(-(abs(v)/stribeck_speed)**2))+1e-5*abs(v)
        if abs(v) < 1e-6 and abs(torque) <= .03675*static_a:
            v = 0.
        else:
            sign = math.copysign(1, v if abs(v) > 1e-6 else torque)
            updated = v+(torque-sign*friction)/3.7e-6*dt
            v = 0. if v*updated < 0 and abs(torque) <= .03675*static_a else updated
        position += v*dt
        if n >= 16000:
            late.append(v*60/math.tau)
    return {"mean_rpm": float(np.mean(late)), "std_rpm": float(np.std(late)),
            "min_rpm": min(late), "max_rpm": max(late)}


def process(path):
    raw = path.read_bytes()
    source = raw.decode('utf-8-sig')
    decoded = analyze(source)
    target = recorded_speed_target(decoded)
    performance, _, _ = summarize(source, target_rpm=target)
    performance.pop('target_rpm_from_test_instruction')
    performance['target_rpm_from_speed_diag'] = target
    performance['limitations'][0] = 'Target comes from recorded RUN speed_diag, not the legacy foc row.'
    diagnostic = [r['values'] for r in decoded['speed_diagnostics'] if r['state'] == 2 and r['mode'] == 1]
    report = {'source': path.as_posix(), 'source_sha256': hashlib.sha256(raw).hexdigest(),
              'firmware_tags': decoded['firmware_tags'], 'speed_config': decoded['speed_config'],
              'recorded_requested_rpm': sorted({r[0]/1000 for r in diagnostic}),
              'performance': performance, 'malformed_records': decoded['malformed_records'],
              'trailing_incomplete_line': source.splitlines()[-1] if not source.endswith('\n') else None,
              'motors': [], 'limitations': [
                  'Replay fixes the recorded PI request; it does not predict closed-loop speed after changing the limiter.',
                  'A limiter bottleneck is observed, but this alone does not prove the unique cause of speed ripple.',
                  'Angle-derived velocity shares the same encoder; it is not an independent tachometer.',
                  'Processing intervals are not sensor timestamps; trace cycles are not ADC trigger timestamps.']}
    groups = []
    generation = max(t['generation'] for t in decoded['trace'] if t['kind'] == 'outer_trace')
    for motor in (1, 2):
        a = np.array([[int(x) for x in line.split(':', 1)[1].split(',')]
                      for line in source.splitlines() if line.startswith('outer_trace:')
                      and int(line.split(':', 1)[1].split(',')[0]) == generation
                      and int(line.split(',')[1]) == motor], dtype=np.int64)
        if a.ndim != 2 or a.shape[1] != 16:
            raise ValueError('Malformed outer trace')
        a = a[np.argsort(a[:, 2])]
        t = np.mod(a[:, 3]-a[0, 3], 2**32)/168e6
        request, target = a[:, 14]*.001, a[:, 8]*.001
        replay_results = []
        for rate in (.2, .5, 1., 2., 1000.):
            output = replay(request, target[0], t, rate)
            replay_results.append({'rate_a_per_s': rate,
                'request_gap_rms_ma': float(np.sqrt(np.mean((request-output)**2))*1000),
                'request_gap_max_ma': float(np.max(np.abs(request-output))*1000),
                'difference_from_recorded_target_rms_ma': float(np.sqrt(np.mean((target-output)**2))*1000)})
        gap_ma = a[:, 14]-a[:, 8]
        trace_summary = next(r for r in decoded['trace'] if r['motor'] == motor and r['generation'] == generation)
        report['motors'].append({'motor': motor, 'trace': trace_summary,
            'span_s': float(t[-1]), 'gap_max_ma': int(max(abs(gap_ma))),
            'gap_exceeds_2ma_fraction': float(np.mean(abs(gap_ma) > 2)),
            'recorded_rate_a_per_s': decoded['speed_config'][2]*.001,
            'fixed_request_time_to_close_max_gap_at_recorded_rate_ms':
                float(max(abs(gap_ma))/(decoded['speed_config'][2]*.001)),
            'fixed_request_replays': replay_results})
        groups.append((a, t))
    return report, groups


def plot(groups, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from scipy.signal import savgol_filter
    fig, axes = plt.subplots(4, 2, figsize=(13, 10), sharex=True, constrained_layout=True)
    for col, (a, t) in enumerate(groups):
        sign = -1 if col == 0 else 1
        position = np.unwrap(a[:, 11]/1000)*sign/7
        derivative = savgol_filter(position, 21, 3, deriv=1, delta=np.mean(np.diff(t)))
        axes[0, col].plot(t, a[:, 12]*60/(math.tau*1000), label='Control feedback')
        axes[0, col].plot(t, derivative*60/math.tau, label='Encoder-angle derivative (42 ms)', alpha=.7)
        axes[0, col].plot(t, a[:, 13]*60/(math.tau*1000), label='Command', ls='--', color='black')
        axes[0, col].set_title(f'M{col+1}: last ~1.02 s before manual stop')
        axes[0, col].set_ylabel('RPM')
        for index, label in ((14, 'PI request'), (8, 'After rate limit'), (7, 'Measured Iq')):
            axes[1, col].plot(t, a[:, index]*sign, label=label, lw=.9)
        axes[1, col].set_ylabel('Mechanical-direction Iq / mA')
        axes[2, col].plot(t, (a[:, 14]-a[:, 8])*sign, label='PI request - limited target')
        axes[2, col].set_ylabel('mA')
        axes[3, col].plot(t, a[:, 15], label='Accepted processing interval')
        axes[3, col].set_ylabel('us')
        axes[3, col].set_xlabel('Time / s')
    for ax in axes.flat:
        ax.legend(fontsize=8)
        ax.grid(alpha=.2)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--plot', type=Path)
    parser.add_argument('--friction-sweep', action='store_true')
    args = parser.parse_args()
    report, groups = process(args.capture)
    if args.friction_sweep:
        report['hypothetical_friction_sweep'] = {'is_identified_hardware_model': False,
            'note': '18 assumed low-speed friction cases; changing slew alone need not remove oscillation.', 'cases': []}
        for fs, fc, vs in itertools.product((.03, .04), (.01, .015, .02), (1., 2., 4.)):
            report['hypothetical_friction_sweep']['cases'].append({
                'static_equivalent_a': fs, 'kinetic_equivalent_a': fc, 'speed_scale_rad_s': vs,
                'old_0_2': friction_example(.2, fs, fc, vs), 'candidate_1_0': friction_example(1., fs, fc, vs)})
    args.output.write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    if args.plot:
        plot(groups, args.plot)
    print('Saved', args.output)
    for r in report['motors']:
        print('Motor', r['motor'], 'complete', r['trace']['complete'], 'max gap mA', r['gap_max_ma'],
              'RMS tracking error mA', round(r['trace']['iq_tracking_error_rms_ma'], 3))


if __name__ == '__main__':
    main()
