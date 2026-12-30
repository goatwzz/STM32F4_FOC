"""Summarize the longest speed-control segment without declaring it smooth.

Uses the actual ADC callback count as a timebase and encoder position for
average mechanical speed. Does not change firmware or infer a unique cause.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np

SAMPLE_PERIOD = 2 * 4199 / 168000000


def summarize(source, target_rpm=35.0, exclude_seconds=2.0):
    frames = []
    for line in source.splitlines():
        if not line.startswith('foc:'): continue
        try: row = [int(x) for x in line[4:].split(',')]
        except ValueError: continue
        if len(row) == 26: frames.append(row)
    segments, segment = [], []
    for row in frames:
        if row[0] == 2 and row[1] == 1:
            segment.append(row)
        elif segment:
            segments.append(segment)
            segment = []
    if segment: segments.append(segment)
    if not segments: raise ValueError('No speed-mode RUN segment was captured.')
    run = np.array(max(segments,key=len),dtype=np.int64)
    t = np.mod(run[:,16]-run[0,16],2**32)*SAMPLE_PERIOD
    select = t >= exclude_seconds
    steady, times = run[select], t[select]
    if len(steady) < 3: raise ValueError('Too few records after the excluded startup interval.')
    report = {'target_rpm_from_test_instruction':target_rpm,
              'target_is_not_transmitted_in_legacy_foc_frame':True,
              'run_records':len(run),'run_observed_span_s':float(t[-1]),
              'excluded_startup_s':exclude_seconds,'analysis_records':len(steady),
              'analysis_span_s':float(times[-1]-times[0]),
              'observed_states':sorted(set(r[0] for r in frames)),
              'fault_states_observed':sorted(set(r[0] for r in frames if r[0]>=3)),
              'final_state':frames[-1][0],
              'adc_fault_codes_during_run':sorted(set(map(int,run[:,12]))),
              'sample_rate_flags_during_run':sorted(set(map(int,run[:,18]))),
              'max_encoder_gap_ms':int(max(r[14] for r in frames)),
              'max_current_math_us':float(max(r[13] for r in frames)/168),
              'max_adc_irq_us':float(max(r[15] for r in frames)/168),
              'motors':[],
              'limitations':['Target speed comes from the test instruction, not a recorded command field.',
                             'The displayed RPM estimator differs from control-loop velocity feedback.',
                             'Approximately 10 Hz foc snapshots do not uniquely identify the origin of speed ripple.',
                             'Encoder-position-derived speed is an interval average, not an instantaneous physical measurement.']}
    for i in (0,1):
        interval_rpm = np.diff(steady[:,10+i])*.001/np.diff(times)*60/(2*np.pi)
        position_mean = (steady[-1,10+i]-steady[0,10+i])*.001/(times[-1]-times[0])*60/(2*np.pi)
        rpm = steady[:,2+i]
        current = steady[:,5+2*i]*steady[:,19+i]
        error = current-steady[:,8+i]
        report['motors'].append({
            'motor':i+1,'position_derived_mean_rpm':float(position_mean),
            'mean_speed_error_rpm':float(position_mean-target_rpm),
            'displayed_rpm_mean':float(np.mean(rpm)),
            'displayed_rpm_min':int(min(rpm)),'displayed_rpm_max':int(max(rpm)),
            'displayed_rpm_std':float(np.std(rpm)),
            'position_interval_rpm_min':float(min(interval_rpm)),
            'position_interval_rpm_max':float(max(interval_rpm)),
            'position_interval_rpm_std':float(np.std(interval_rpm)),
            'id_mean_ma':float(np.mean(steady[:,4+2*i])),
            'id_rms_ma':float(np.sqrt(np.mean(steady[:,4+2*i]**2))),
            'iq_error_mean_ma':float(np.mean(error)),
            'iq_error_rms_ma':float(np.sqrt(np.mean(error**2))),
            'iq_error_max_abs_ma':int(max(abs(error))),
            'iq_target_observed_max_slew_a_per_s':float(np.max(np.abs(np.diff(steady[:,8+i])*.001/np.diff(times)))),
        })
    return report, run, t


def plot_run(run, t, target, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font = Path('C:/Windows/Fonts/msyh.ttc')
    if font.exists():
        font_manager.fontManager.addfont(str(font))
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(font)).get_name()
    plt.rcParams['axes.unicode_minus'] = False
    colors = ['#1967a3','#b65b17']
    fig, axes = plt.subplots(3,1,figsize=(11,8),sharex=True,constrained_layout=True)
    for i,color in enumerate(colors):
        axes[0].plot(t,run[:,2+i],color=color,lw=1.1,label=f'M{i+1}')
        axes[1].plot(t,run[:,5+2*i]*run[:,19+i],color=color,lw=1.1,label=f'M{i+1} Iq 反馈')
        axes[1].plot(t,run[:,8+i],color=color,lw=.9,ls='--',alpha=.7,label=f'M{i+1} Iq 目标')
        axes[2].plot(t,run[:,4+2*i],color=color,lw=1.0,label=f'M{i+1}')
    axes[0].axhline(target,color='black',lw=1,ls='--',label=f'目标 {target:g} RPM')
    axes[0].set_title('使能映射修正后的实机记录：平均转速正确，速度波动仍明显',loc='left')
    axes[0].set_ylabel('串口 RPM 估计')
    axes[1].set_ylabel('统一机械方向的 Iq / mA')
    axes[2].set_ylabel('Id / mA')
    axes[2].set_xlabel('从首条 RUN 记录起的时间 / s')
    axes[2].axhline(0,color='black',lw=.7)
    for ax in axes:
        ax.axvspan(0,2,color='gray',alpha=.1)
        ax.grid(alpha=.2)
        ax.legend(loc='upper right',ncol=3,fontsize=8)
    axes[2].set_ylim(-10,10)
    path.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(path,dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',type=Path)
    parser.add_argument('--target',type=float,default=35)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--plot',type=Path)
    args = parser.parse_args()
    raw = args.capture.read_bytes()
    report,run,t = summarize(raw.decode('utf-8-sig'),args.target)
    report['source_sha256'] = hashlib.sha256(raw).hexdigest()
    if args.output: args.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    if args.plot: plot_run(run,t,args.target,args.plot)
    print(json.dumps(report,indent=2))


if __name__ == '__main__': main()
