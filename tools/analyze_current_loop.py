"""Explicit small-signal current-loop model; do not infer hardware success."""
from pathlib import Path
import json
import math
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
DT=2*4199/168000000

def poles(r,l,kp,ki,tf,delay,tustin):
    # State: i[k], LPF previous value, integral, previous error, voltage FIFO.
    size=4+delay
    a=math.exp(-r*DT/l)
    b=(1-a)/r
    alpha=tf/(tf+DT)
    def step(x):
        y=alpha*x[1]+(1-alpha)*x[0]
        error=-y
        integral=x[2]+ki*DT*((error+x[3])*.5 if tustin else error)
        u=kp*error+integral
        applied=x[4] if delay else u
        out=[a*x[0]+b*applied,y,integral,error]
        if delay: out += list(x[5:])+[u]
        return np.array(out)
    matrix=np.column_stack([step(np.eye(size)[i]) for i in range(size)])
    return np.linalg.eigvals(matrix)

def main():
    result={'dt_us':DT*1e6,'models':[]}
    for name,kp,ki,tf,tustin in [('current_firmware',.1*12.8,250*12.8,.00015,False),
                                  ('deng_example',5,1000,.002,True)]:
        records=[]
        for r in [2.55,4.4]:
            for l in [.0003,.0009,.0018]:
                for delay in [0,1,2]:
                    root=poles(r,l,kp,ki,tf,delay,tustin)
                    records.append({'r_ohm':r,'l_h':l,'delay_samples':delay,
                                    'spectral_radius':float(max(abs(root)))})
        result['models'].append({'name':name,'kp_v_per_a':kp,'ki_v_per_as':ki,
                                'filter_ms':tf*1000,'all_linear_cases_stable':all(x['spectral_radius']<1 for x in records),
                                'worst_spectral_radius':max(x['spectral_radius'] for x in records),'cases':records})
    result['timing']={
       'half_carrier_us':4199/168,
       'cc4_to_bottom_us':4000/168,
       'adc_scan_us':2*(15+12)/21,
       'remaining_to_bottom_from_adc_ready_us':4000/168-2*(15+12)/21,
       'observed_adc_irq_us':5890/168,
       'observed_current_math_us':1655/168,
       'warning':'Full ISR maximum is not the measured write phase of each motor. Crossing is a risk, not proof of this capture.'}
    result['bounds']={
       'encoder_phase_error_rad_at_35rpm_3ms':35*2*math.pi/60*7*.003,
       'cross_coupling_v_at_35rpm_25ma':35*2*math.pi/60*7*.0009*.025,
       'resistive_v_at_minus_250ma':2.55*(-.25),
       'd_pi_p_term_v_at_minus_250ma':.1*12.8*.25,
       'd_pi_integral_rate_v_per_s_at_minus_250ma':250*12.8*.25,
    }
    destination=ROOT/'audit/current_loop_analysis.json'
    destination.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    for model in result['models']:
        print(model['name'],'all_linear_cases_stable=',model['all_linear_cases_stable'],
              'worst_radius=',round(model['worst_spectral_radius'],8))
    print('Timing:',result['timing'])
    print('Bounds:',result['bounds'])
    print('These conclusions apply to the stated linear RL + LPF + PWM-delay model only.')

if __name__=='__main__': main()
