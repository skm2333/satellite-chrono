"""Exercise report assembly, independent of the video encoder and optional browser."""
import unittest
from config_a.phase6 import pose, phase, study, read, rows, CASES


class ReportTests(unittest.TestCase):
    def test_order_of_quaternion(self):
        row={"robot_"+k:str(i) for i,k in enumerate(("rx","ry","rz","qw","qx","qy","qz"))}
        self.assertEqual(pose(row,"robot"),list(range(7)))

    def test_axial_pose(self):
        self.assertEqual(pose({"robot_x_m":"-1.9"},"robot"),[-1.9,0,0,1,0,0,0])

    def test_spatial_pose(self):
        r=next(rows(phase(5)/"B6"/"history.csv"))
        self.assertEqual(pose(r,"robot")[1],float(r["robot_ry"]))
        from math import cos, sin, radians
        a=radians(5)
        self.assertEqual(pose(r,"robot")[3:], [cos(a),0.,0.,sin(a)])

    def test_event_selection(self):
        for key,n in CASES.items():
            captured=key not in ("A2","B6")
            m=read(phase(n)/key/"metrics.json")[2]
            series=study([dict(case=key,phase=n,captured=captured,stable=m.get("stable"),
                               event="test",python_ms=0,refined_ms=0)])
            self.assertEqual([v["step_us"] for v in series],[100,50,25])
            field={"A2":"contact_end_s","B6":"normal_zero_s"}.get(key,"capture_s")
            self.assertEqual(series[-1]["time_ms"],m[field]*1000)

    def test_eight_cases(self):
        self.assertEqual(set(CASES),set("A2 A3 A4 A5 A6 B4 B5 B6".split()))
