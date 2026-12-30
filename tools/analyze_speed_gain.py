"""Discrete speed-loop design checks; assumptions do not identify the real plant."""
import itertools
import json
from pathlib import Path
import numpy as np
from scipy.linalg import expm
from analyze_outer_speed import friction_example


def poles(kp, torque_acceleration_gain, current_tau, period_ms):
    # Exact mechanical + first-order current plant at 1 ms. Encoder velocity
    # uses position increments, then the actual 10 ms LPF. PI holds Iq for
    # 5 or 6 ms. Amplitude/rate constraints are inactive in this linear model.
    dt = .001
    plant = np.array([[0, 1, 0, 0], [0, -1e-5/3.7e-6, torque_acceleration_gain, 0],
                      [0, 0, -1/current_tau, 1/current_tau], [0, 0, 0, 0]], float)
    step = expm(plant*dt)
    def advance(x):
        velocity, current, filtered, integral = x
        position = 0.
        integral += .015*(-filtered)*period_ms*dt
        command = -kp*filtered+integral
        for _ in range(period_ms):
            previous = position
            position, velocity, current, _ = step@np.array([position, velocity, current, command])
            filtered += ((position-previous)/dt-filtered)/11
        return np.array([velocity, current, filtered, integral])
    matrix = np.column_stack([advance(np.eye(4)[i]) for i in range(4)])
    return np.linalg.eigvals(matrix)


def main():
    report = {'is_identified_hardware_model': False, 'linear_cases': [], 'friction_cases': [],
        'assumptions': {'ki_a_per_rad': .015, 'current_rate_a_per_s': 1.,
            'filter_s': .010, 'encoder_update_s': .001, 'nominal_inertia_kg_m2': 3.7e-6,
            'nominal_torque_nm_per_a': .03675, 'viscous_nm_per_rad_s': 1e-5},
        'limitations': ['Friction and current dynamics are assumed, not measured parameter estimates.',
            'Discrete linear poles exclude active rate/amplitude constraints; the nonlinear sweep includes them.',
            'These checks cannot certify hardware speed ripple or eliminate encoder/motor torque ripple.']}
    for kp in (.003, .006, .008):
        for gain, tau, period in itertools.product((5000., 10000., 20000.), (.0005, .001, .002), (5, 6)):
            roots = poles(kp, gain, tau, period)
            report['linear_cases'].append({'kp': kp, 'torque_acceleration_gain': gain,
                'current_tau_s': tau, 'period_ms': period,
                'spectral_radius': float(max(abs(roots)))})
        for fs, fc, vs in itertools.product((.03, .04), (.01, .015, .02), (1., 2., 4.)):
            report['friction_cases'].append({'kp': kp, 'static_equivalent_a': fs,
                'kinetic_equivalent_a': fc, 'speed_scale_rad_s': vs,
                **friction_example(1., fs, fc, vs, kp)})
    report['summary'] = []
    for kp in (.003, .006, .008):
        linear = [r for r in report['linear_cases'] if r['kp'] == kp]
        nonlinear = [r for r in report['friction_cases'] if r['kp'] == kp]
        row = {'kp': kp, 'linear_case_count': len(linear),
            'all_linear_cases_stable': all(r['spectral_radius'] < 1 for r in linear),
            'worst_spectral_radius': max(r['spectral_radius'] for r in linear),
            'nonlinear_case_count': len(nonlinear),
            'nonlinear_std_exceeds_1rpm_count': sum(r['std_rpm'] > 1 for r in nonlinear),
            'worst_nonlinear_std_rpm': max(r['std_rpm'] for r in nonlinear)}
        report['summary'].append(row)
        print(row)
    destination = Path(__file__).resolve().parents[1]/'audit/speed_gain_design_20261111.json'
    destination.write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    print('Saved', destination)


if __name__ == '__main__':
    main()
