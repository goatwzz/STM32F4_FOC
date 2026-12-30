"""Analyze baseline UART1 evidence, without treating commanded PWM as measured PWM."""
import argparse
import json
import math
from pathlib import Path
import re
import statistics


def describe(values):
    return {"min": min(values), "mean": statistics.mean(values), "max": max(values)} if values else None


def recorded_speed_target(report):
    """Require one recorded RUN speed request; never assume the test was 35 RPM."""
    targets = {r['values'][0] for r in report['speed_diagnostics']
               if r['state'] == 2 and r['mode'] == 1}
    if len(targets) != 1:
        raise ValueError('Expected one constant RUN speed target in speed_diag.')
    return next(iter(targets))/1000


def analyze(text, bus=12.8, timer_period=4200):
    frames, groups, headers, ends, alignment, travel = [], {}, {}, set(), None, None
    owner = None
    speed_rows, speed_config = [], None
    route_mask, route_rows = 0, {}
    malformed = []
    lengths = {"foc": 26, "align_diag": 15, "align_travel": 8,
               "trace_begin": 5, "trace": 15, "trace_end": 1, "owner_diag": 10,
               "route_status": 1, "route_diag": 18,
               "outer_trace": 16, "speed_diag": 13, "speed_cfg": 5}
    # Finds records even if a terminal's copy operation joined several lines.
    for match in re.finditer(r"(trace_begin|trace_end|outer_trace|speed_diag|speed_cfg|align_travel|align_diag|owner_diag|route_status|route_diag|trace|foc):\s*([-\d,]+)", text):
        kind = match[1]
        try:
            row = [int(x) for x in match[2].split(",")]
        except ValueError:
            malformed.append(kind)
            continue
        if len(row) != lengths[kind]:
            malformed.append(f"{kind}:{len(row)} fields")
            continue
        if kind == "foc": frames.append(row)
        elif kind == "align_diag": alignment = row
        elif kind == "align_travel": travel = row
        elif kind == "owner_diag": owner = row
        elif kind == "speed_diag":
            speed_rows.append({"state": frames[-1][0] if frames else None,
                               "mode": frames[-1][1] if frames else None, "values": row})
        elif kind == "speed_cfg": speed_config = row
        elif kind == "route_status":
            # A new start clears the retained rows. Do not join separate tests.
            if row[0] < route_mask: route_rows.clear()
            route_mask = row[0]
        elif kind == "route_diag":
            if 0 <= row[0] < 6 and row[1] == row[0] // 3 + 1 and row[2] == row[0] % 3 + 1:
                route_rows[row[0]] = row
            else: malformed.append('route_diag:invalid case identity')
        elif kind == "trace_begin": headers[row[0]] = row
        elif kind == "trace_end": ends.add(row[0])
        elif kind in ("trace", "outer_trace"):
            if row[1] not in (1, 2) or row[2] < 0:
                malformed.append(f"{kind}:invalid motor or index")
            else:
                groups.setdefault((kind, row[0], row[1]), []).append(row)
    running = [r for r in frames if r[0] == 2]
    result = {"bus_v": bus, "foc_records": len(frames), "running_records": len(running),
              "last_state": frames[-1][0] if frames else None,
              "alignment": alignment, "travel": travel, "owner_diagnostic": owner,
              "firmware_tags": sorted(set(re.findall(r"(?m)^fw:([A-Za-z0-9_-]+)\r?$", text))),
              "malformed_records": malformed,
              "speed_diagnostics": speed_rows, "speed_config": speed_config,
              "running_current_ma": {name: describe([r[i] for r in running]) for name, i in
                                     (("id1", 4), ("iq1", 5), ("id2", 6), ("iq2", 7))},
              "trace": [],
              "limitations": ["CCR fields are commanded preloads, not physical PWM measurements.",
                              "Slow foc snapshots cannot prove fast-loop stability or identify its failure cause.",
                              "Voltage/current sign statistics alone do not establish plant polarity during transients."]}
    result["limitations"].append("Encoder interval is between accepted foreground processing updates, not a sensor hardware timestamp. Trace cycles mark ISR processing, not ADC trigger time.")
    for (kind, generation, motor), rows in sorted(groups.items()):
        rows.sort(key=lambda r: r[2])
        header = headers.get(generation)
        expected = header[motor + 1] if header and motor in (1, 2) else None
        complete = bool(header and generation in ends and expected == len(rows)
                        and [r[2] for r in rows] == list(range(len(rows))))
        clock = header[4] if header else 168000000
        intervals = [((b[3] - a[3]) & 0xFFFFFFFF) * 1e6 / clock for a, b in zip(rows, rows[1:])]
        # Verify inverse Park -> line voltages -> CCR conversion with telemetry quantization.
        line_errors = []
        for r in rows if kind == "trace" else []:
            d, q, angle = r[9] / 1e6, r[10] / 1e6, r[11] / 1000
            alpha = d * math.cos(angle) - q * math.sin(angle)
            beta = d * math.sin(angle) + q * math.cos(angle)
            abc = (alpha, -.5 * alpha + math.sqrt(3) / 2 * beta,
                   -.5 * alpha - math.sqrt(3) / 2 * beta)
            for a, b in ((0, 1), (1, 2)):
                line_errors.append(abs((r[12 + a] - r[12 + b]) / timer_period - (abc[a] - abc[b])))
        large_id = [r for r in rows if abs(r[6]) > 120]
        result["trace"].append({
            "kind": kind, "generation": generation, "motor": motor, "records": len(rows), "complete": complete,
            "stop_state": header[1] if header else None, "interval_us": describe(intervals),
            "currents_ma": {name: describe([r[i] for r in rows]) for name, i in
                            (("ia", 4), ("ib", 5), ("id", 6), ("iq", 7), ("iq_target", 8))},
            "ud_v": describe([r[9] * bus / 1e6 for r in rows]),
            "uq_v": describe([r[10] * bus / 1e6 for r in rows]),
            "max_command_line_error_duty": max(line_errors) if line_errors else None,
            "iq_tracking_error_rms_ma": math.sqrt(statistics.mean((r[7]-r[8])**2 for r in rows)),
            "large_id_records": len(large_id),
            "ud_opposes_large_id_fraction": (sum(r[9] * r[6] < 0 for r in large_id) / len(large_id)) if large_id else None,
        })
        if kind == "outer_trace":
            rpm_per_mrad = 60 / (math.tau * 1000)
            result["trace"][-1]["speed"] = {
                "control_rpm": describe([r[12]*rpm_per_mrad for r in rows]),
                "command_rpm": describe([r[13]*rpm_per_mrad for r in rows]),
                "speed_error_rms_rpm": math.sqrt(statistics.mean(((r[13]-r[12])*rpm_per_mrad)**2 for r in rows)),
                "pi_request_electrical_ma": describe([r[14] for r in rows]),
                "request_minus_target_rms_ma": math.sqrt(statistics.mean((r[14]-r[8])**2 for r in rows)),
                "encoder_processing_interval_us": describe([r[15] for r in rows]),
            }
    result["fast_data_available"] = bool(result["trace"])
    result['wiring_completed_mask'] = route_mask
    result['wiring_complete'] = route_mask == 63 and set(route_rows) == set(range(6))
    result['wiring_rows'] = []
    for index, r in sorted(route_rows.items()):
        result['wiring_rows'].append({
            'row':index,'pwm':r[1],'enable_mask':r[2],'enable_readback':r[3],
            'adc_group_norm_ma':r[4:6],'physical_signed_ma':r[6:10],
            'samples':r[10:12],'compare':r[12:15],
            'cr1':r[15],'ccer':r[16],'bdtr':r[17],
            'checks':{'enable_readback_matches':r[2] == r[3],
                      'samples_sufficient':min(r[10:12]) >= 32,
                      'counter_enabled':bool(r[15] & 1),
                      'updates_enabled':not bool(r[15] & 2),
                      'three_pwm_channels_enabled':r[16] & 0x111 == 0x111,
                      'main_output_enabled':bool(r[17] & 0x8000),
                      'alpha_vector_commanded':r[12] > r[13] and r[13] == r[14]}})
    result['wiring_candidates'] = []
    if result['wiring_complete']:
        for pwm in (1,2):
            rows = result['wiring_rows'][3*(pwm-1):3*pwm]
            candidate = {'pwm':pwm,'adc_group_candidate':None,'enable_mask_candidate':None}
            if not all(all(row['checks'].values()) for row in rows):
                candidate['status'] = 'register, sample or pin readback check failed'
            else:
                both = rows[2]['adc_group_norm_ma']
                group = 0 if both[0] >= both[1] else 1
                if both[group] < 25:
                    candidate['status'] = 'no current response even with both enable pins high'
                elif both[1-group] >= .25*both[group] + 10:
                    candidate['status'] = 'both ADC groups respond; ownership unresolved'
                else:
                    candidate['adc_group_candidate'] = group
                    enable = [row['enable_mask'] for row in rows[:2]
                              if row['adc_group_norm_ma'][group] >= 25 and
                              row['adc_group_norm_ma'][1-group] < .25*row['adc_group_norm_ma'][group]+10]
                    if len(enable) == 1:
                        candidate['enable_mask_candidate'] = enable[0]
                        candidate['status'] = 'unique response candidate; not applied automatically'
                    else:
                        candidate['status'] = 'ADC group observed, single enable pin unresolved'
            result['wiring_candidates'].append(candidate)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--bus", type=float, default=12.8)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    raw = args.capture.read_bytes()
    try:
        source = raw.decode("utf-8-sig")
    except UnicodeDecodeError:
        source = raw.decode("gb18030", errors="replace")
    report = analyze(source, args.bus)
    output = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    if args.output: args.output.write_text(output, encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()
