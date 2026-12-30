"""Synthetic telemetry only. No serial connection or motor commands."""
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from axis_feedback import Resistance, dashboard


def sample(t, stationary=1, sign=1, current=88):
    travel=t/12
    pos=[travel,0] if stationary==1 else [0,travel]
    rpm=[14,0] if stationary==1 else [0,14]
    polarity=1 if stationary==1 else -1
    return [1,'h',t,2,sign*100,pos[0],sign*pos[1],rpm[0],sign*rpm[1],
            -polarity*current,polarity*sign*current,-polarity*100,polarity*sign*100,6,0]


class FeedbackTests(unittest.TestCase):
    def test_symmetric_detection_and_release(self):
        for side in (0,1):
            for sign in (1,-1):
                watch=Resistance()
                for tick in range(0,161,20):
                    watch.update(sample(tick,side,sign))
                self.assertEqual(watch.axis,side)
                row=sample(180,side,sign)
                row[5:7]=[0,0]
                watch.update(row)
                self.assertIsNone(watch.axis)

    def test_rejects_short_or_unloaded_events(self):
        for ticks,current in ((range(0,101,20),88),(range(0,301,20),4)):
            watch=Resistance()
            for t in ticks: watch.update(sample(t,current=current))
            self.assertIsNone(watch.axis)

    def test_resets_on_gap_fault_or_mode_change(self):
        for index,value in ((0,2),(1,'p'),(2,400),(14,5)):
            watch=Resistance()
            for t in range(0,161,20): watch.update(sample(t))
            self.assertEqual(watch.axis,1)
            row=sample(180)
            row[index]=value
            watch.update(row)
            self.assertIsNone(watch.axis)

    def test_units_and_rotation(self):
        row=sample(140)
        row[5:11]=[90,-45,50,-100,5,-15]
        self.assertEqual(dashboard('h',row)[2],(-90,45))
        for op,values,unit in [('v',(50,-100),'RPM'),('i',(5,-15),'mA')]:
            row[1]=op
            self.assertEqual(dashboard(op,row)[:2],(values,unit))
            self.assertIsNone(dashboard('h',row)[0])


if __name__=='__main__':
    unittest.main()
