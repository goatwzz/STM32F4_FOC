"""Real-capture decoding and wrap/truncation checks for the fault recorder."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("uart_analysis", ROOT / "tools/analyze_uart_capture.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class CaptureTests(unittest.TestCase):
    def test_real_combined_openloop_and_70rpm_uses_recorded_target(self):
        capture = ROOT / 'docs/measurements/uart1_20261111_163725_293_COM24.txt'
        result = module.analyze(capture.read_text(encoding='utf-8'))
        self.assertEqual(module.recorded_speed_target(result),70)
        self.assertEqual(result['firmware_tags'],['speed-ref-ramp-20261111'])
        self.assertEqual(result['last_state'],0)
        self.assertEqual(result['malformed_records'],[])
        self.assertEqual([t['records'] for t in result['trace']],[512,512])
        self.assertTrue(all(t['complete'] for t in result['trace']))
        self.assertTrue(all(t['speed']['request_minus_target_rms_ma'] < 1 for t in result['trace']))

    def test_recorded_speed_target_70_ignores_alignment(self):
        report = {'speed_diagnostics': [
            {'state':1,'mode':1,'values':[35000]},
            {'state':2,'mode':1,'values':[70000]},
            {'state':2,'mode':1,'values':[70000]}]}
        self.assertEqual(module.recorded_speed_target(report),70)

    def test_recorded_negative_speed_target(self):
        report = {'speed_diagnostics':[{'state':2,'mode':1,'values':[-35000]}]}
        self.assertEqual(module.recorded_speed_target(report),-35)

    def test_missing_or_changed_speed_target_is_not_assumed(self):
        with self.assertRaises(ValueError):
            module.recorded_speed_target({'speed_diagnostics':[]})
        with self.assertRaises(ValueError):
            module.recorded_speed_target({'speed_diagnostics':[
                {'state':2,'mode':1,'values':[35000]},
                {'state':2,'mode':1,'values':[70000]}]})

    def test_outer_trace_has_velocity_instead_of_pwm(self):
        capture = '\n'.join((
            'trace_begin:2,0,2,0,168000000',
            'outer_trace:2,1,0,100,0,0,1,-10,-10,0,-2000,0,2000,3665,-25,1000',
            'outer_trace:2,1,1,336100,0,0,-1,-11,-10,0,-2000,0,2100,3665,-25,1040',
            'trace_end:2',
            'foc:2,1,35,35,0,0,0,0,0,0,0,0,0,0,1,0,100,100,1,-1,1,0,0,0,0,0',
            'speed_diag:35000,35000,35000,19099,20000,-25,25,-10,10,-8,8,1000,1040',
            'speed_cfg:3000,15000,200,10000,5000'))
        result = module.analyze(capture)
        self.assertEqual(result['malformed_records'],[])
        trace = result['trace'][0]
        self.assertTrue(trace['complete'])
        self.assertEqual(trace['kind'],'outer_trace')
        self.assertIsNone(trace['max_command_line_error_duty'])
        self.assertEqual(trace['interval_us']['mean'],2000)
        self.assertAlmostEqual(trace['speed']['control_rpm']['min'],19.098593171)
        self.assertAlmostEqual(trace['speed']['command_rpm']['mean'],34.998172)
        self.assertEqual(trace['speed']['request_minus_target_rms_ma'],15)
        self.assertEqual(trace['speed']['encoder_processing_interval_us']['mean'],1020)
        self.assertAlmostEqual(trace['iq_tracking_error_rms_ma'],2**-.5)
        self.assertEqual(result['speed_config'],[3000,15000,200,10000,5000])
        self.assertEqual(result['speed_diagnostics'][0]['state'],2)
        self.assertEqual(result['speed_diagnostics'][0]['values'][0],35000)

    def test_truncated_outer_trace_is_rejected(self):
        result = module.analyze('outer_trace:1,1,0,100,0,0,0,0,0,0,0,0,10,20,30')
        self.assertFalse(result['fast_data_available'])
        self.assertEqual(result['malformed_records'],['outer_trace:15 fields'])

    def test_real_outer_speed_capture_is_complete_but_not_smooth(self):
        capture = ROOT / 'docs/measurements/uart1_20261111_115125_098_COM24.txt'
        result = module.analyze(capture.read_text(encoding='utf-8'))
        self.assertEqual(result['firmware_tags'],['speed-observe-20261111'])
        self.assertEqual(result['last_state'],0)
        self.assertEqual(result['speed_config'],[3000,15000,200,10000,5000])
        self.assertEqual([t['records'] for t in result['trace']],[512,512])
        self.assertTrue(all(t['complete'] for t in result['trace']))
        for t in result['trace']:
            self.assertIsNone(t['max_command_line_error_duty'])
            self.assertLess(t['iq_tracking_error_rms_ma'],2.5)
            self.assertGreater(t['speed']['speed_error_rms_rpm'],20)
        # Capture ends in a partial slow record after the complete frozen dump.
        self.assertEqual(result['malformed_records'],['speed_diag'])

    def test_real_slew_fix_closes_request_gap_but_ripple_remains(self):
        capture = ROOT / 'docs/measurements/uart1_20261111_121854_165_COM24.txt'
        result = module.analyze(capture.read_text(encoding='utf-8'))
        self.assertEqual(result['firmware_tags'],['outer-slew-20261111'])
        self.assertEqual(result['speed_config'],[3000,15000,1000,10000,5000])
        self.assertEqual(result['last_state'],0)
        self.assertEqual([t['records'] for t in result['trace']],[512,512])
        for t in result['trace']:
            self.assertTrue(t['complete'])
            self.assertLess(t['speed']['request_minus_target_rms_ma'],1)
            self.assertGreater(t['speed']['speed_error_rms_rpm'],10)

    def test_real_gain_change_reactivates_limiter_during_stutter(self):
        capture = ROOT / 'docs/measurements/uart1_20261111_124435_602_COM24.txt'
        result = module.analyze(capture.read_text(encoding='utf-8'))
        self.assertEqual(result['firmware_tags'],['speed-gain-us-20261111'])
        self.assertEqual(result['speed_config'],[8000,15000,1000,10000,5000])
        self.assertEqual(result['last_state'],0)
        self.assertEqual([t['records'] for t in result['trace']],[512,512])
        for t in result['trace']:
            self.assertTrue(t['complete'])
            self.assertGreater(t['speed']['request_minus_target_rms_ma'],3)
            self.assertLess(t['speed']['control_rpm']['min'],2)
            self.assertLess(t['iq_tracking_error_rms_ma'],3)

    def test_real_failure_is_not_a_success(self):
        result = module.analyze((ROOT / "docs/measurements/uart1_current_failure_20261110.txt").read_text(encoding="utf-8-sig"))
        self.assertEqual(result["last_state"], 6)
        self.assertGreater(result["running_records"], 20)
        self.assertLess(result["running_current_ma"]["id1"]["mean"], -200)
        self.assertFalse(result["fast_data_available"])

    def test_wrap_and_command_reconstruction(self):
        capture = "\n".join(("trace_begin:1,11,2,0,168000000",
          "trace:1,1,0,4294967000,-250,125,-250,0,0,25000,0,0,2179,2021,2021",
          "trace:1,1,1,8102,-250,125,-250,0,0,25000,0,0,2179,2021,2021", "trace_end:1"))
        result = module.analyze(capture)["trace"][0]
        self.assertTrue(result["complete"])
        self.assertAlmostEqual(result["interval_us"]["mean"], 49.988095238)
        self.assertLess(result["max_command_line_error_duty"], .0002)
        self.assertEqual(result["ud_opposes_large_id_fraction"], 1)

    def test_missing_end_marker(self):
        result = module.analyze("trace_begin:1,11,1,0,168000000\ntrace:1,1,0,1,0,0,0,0,0,0,0,0,2100,2100,2100")
        self.assertFalse(result["trace"][0]["complete"])

    def test_owner_diagnostic_and_firmware_tag(self):
        result = module.analyze("owner_diag:3,0,135,0,0,132,1000,1000,1000,1000\nfw:adc-owner-20261110\n")
        self.assertEqual(result['owner_diagnostic'][:6],[3,0,135,0,0,132])
        self.assertEqual(result['firmware_tags'],['adc-owner-20261110'])

    def test_complete_real_overspeed_capture(self):
        capture = ROOT / 'docs/measurements/uart1_20261110_094139_509_COM24.txt'
        result = module.analyze(capture.read_text(encoding='utf-8'))
        self.assertEqual(result['last_state'],5)
        self.assertEqual([r['records'] for r in result['trace']],[512,512])
        self.assertTrue(all(r['complete'] for r in result['trace']))

    def test_real_owner_failure_is_no_response(self):
        result = module.analyze((ROOT / 'docs/measurements/uart1_20261111_094845_507_COM24.txt').read_text(encoding='utf-8'))
        self.assertEqual(result['last_state'],12)
        self.assertEqual(result['owner_diagnostic'],[1,1,1,1,0,0,1000,1000,0,0])
        self.assertFalse(result['wiring_complete'])
        self.assertEqual(result['wiring_candidates'],[])

    @staticmethod
    def matrix_capture(no_power=False):
        rows = [[0,0],[0,135],[0,135],[132,0],[0,0],[132,0]]
        return '\n'.join('route_status:63\nroute_diag:'+','.join(map(str,
            [i,i//3+1,i%3+1,i%3+1,*([0,0] if no_power else norm),0,0,0,0,1000,1000,2241,1958,1958,33,4369,32768]))
            for i,norm in enumerate(rows))

    def test_wiring_matrix_distinguishes_enable_and_adc(self):
        result = module.analyze(self.matrix_capture())
        self.assertTrue(result['wiring_complete'])
        self.assertEqual([r['adc_group_candidate'] for r in result['wiring_candidates']],[1,0])
        self.assertEqual([r['enable_mask_candidate'] for r in result['wiring_candidates']],[2,1])
        # Repeated transmission after stop does not create duplicate cases.
        self.assertEqual(len(module.analyze(self.matrix_capture()*2)['wiring_rows']),6)

    def test_wiring_matrix_does_not_guess_with_no_response(self):
        result = module.analyze(self.matrix_capture(no_power=True))
        self.assertTrue(result['wiring_complete'])
        self.assertTrue(all(r['adc_group_candidate'] is None for r in result['wiring_candidates']))

    def test_wiring_matrix_requires_all_six_rows(self):
        capture = self.matrix_capture().splitlines()
        result = module.analyze('\n'.join(capture[:-2]))
        self.assertFalse(result['wiring_complete'])
        self.assertEqual(result['wiring_candidates'],[])

    def test_real_matrix_confirms_adc_and_enable_routes(self):
        capture = ROOT / 'docs/measurements/uart1_20261111_101245_368_COM24.txt'
        result = module.analyze(capture.read_text(encoding='utf-8'))
        self.assertTrue(result['wiring_complete'])
        self.assertEqual([r['adc_group_candidate'] for r in result['wiring_candidates']],[1,0])
        self.assertEqual([r['enable_mask_candidate'] for r in result['wiring_candidates']],[2,1])
        self.assertTrue(all(all(row['checks'].values()) for row in result['wiring_rows']))
        self.assertEqual(result['firmware_tags'],['route-matrix-20261111'])


if __name__ == "__main__": unittest.main()
