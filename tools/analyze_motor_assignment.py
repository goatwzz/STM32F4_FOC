"""Compare current-group/PWM association against the recorded PMSM equation.

This is a consistency test, not an identification of true R/L or measured PWM.
Only separate bridge excitation can directly verify current ownership.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.signal import savgol_filter
from analyze_uart_capture import analyze


def assignment_report(source, bus=12.8):
    metadata = analyze(source, bus)
    if len(metadata['trace']) != 2 or not all(r['complete'] for r in metadata['trace']):
        raise ValueError('Exactly one complete generation with two motors is required.')
    groups = {}
    for line in source.splitlines():
        if line.startswith('trace:'):
            row = [int(v) for v in line[6:].split(',')]
            groups.setdefault(row[1], []).append(row)
    origin = min(rows[0][3] for rows in groups.values())
    signals = {}
    for motor, rows in groups.items():
        r = np.array(sorted(rows, key=lambda a: a[2]), dtype=float)
        t = np.mod(r[:,3] - origin, 2**32) / 168e6
        dt = float(np.median(np.diff(t)))
        theta = np.unwrap(r[:,11]/1000)
        we = savgol_filter(theta,51,3,deriv=1,delta=dt)
        cs, sn = np.cos(theta), np.sin(theta)
        vd, vq = r[:,9]*bus/1e6, r[:,10]*bus/1e6
        u = np.column_stack([vd*cs-vq*sn, vd*sn+vq*cs])
        current = np.column_stack([r[:,4]/1000,(r[:,4]+2*r[:,5])/1000/np.sqrt(3)])
        filtered = savgol_filter(current,51,3,axis=0)
        di = savgol_filter(current,51,3,deriv=1,delta=dt,axis=0)
        signals[motor] = dict(t=t,theta=theta,we=we,u=u,current=current,filtered=filtered,di=di)
    result = {'comparisons':[], 'method': 'Fixed R/L/flux PMSM voltage residual, SG(51,3) current/angle smoothing; trim 30 edge samples.',
              'limits': ['PWM fields are commands, not measured bridge voltages.',
                         'Motor R/L/flux, inverter drops and angle extrapolation are approximate.',
                         'Cross association is strongly supported; separate bridge excitation must verify it.']}
    k = slice(30,-30)
    for measured, a in signals.items():
        for pwm, b in signals.items():
            u = np.column_stack([np.interp(a['t'],b['t'],b['u'][:,c]) for c in (0,1)])
            theta = np.interp(a['t'],b['t'],b['theta'])
            we = np.interp(a['t'],b['t'],b['we'])
            emf = .0035*np.column_stack([-we*np.sin(theta),we*np.cos(theta)])
            cases = []
            for resistance in (2.55,4.4):
                for inductance in (.0003,.0009,.0018):
                    prediction = resistance*a['filtered'] + inductance*a['di'] + emf
                    residual = prediction[k] - u[k]
                    cases.append({'r_ohm': resistance,'l_h': inductance,
                                  'rms_voltage_residual_v': float(np.sqrt(np.mean(residual**2)))})
            result['comparisons'].append({
                'recorded_current_motor':measured,'candidate_pwm_motor':pwm,
                'current_alpha_voltage_correlation':float(np.corrcoef(u[:,0],a['filtered'][:,0])[0,1]),
                'command_dot_current_mean':float(np.mean(np.sum(u*a['current'],axis=1))),
                'fixed_model_cases':cases})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',type=Path)
    parser.add_argument('--bus',type=float,default=12.8)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    raw = args.capture.read_bytes()
    report = assignment_report(raw.decode('utf-8-sig'),args.bus)
    report['source_sha256'] = hashlib.sha256(raw).hexdigest()
    output = json.dumps(report,indent=2)+'\n'
    if args.output: args.output.write_text(output,encoding='utf-8')
    print(output)


if __name__ == '__main__': main()
