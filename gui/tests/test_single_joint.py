import unittest
from app.position_move import PositionController
from test_position_move import motor, reply
from app.manual_control import ManualController

class SingleJointTests(unittest.TestCase):
    def setUp(self):
        self.m=PositionController();self.m.connection(True)
        self.c=ManualController();self.c.connection(True,0)
        self.c.response(motor(),0)
        for t in (240,241): self.m.response(reply(t),self.c,0)
        self.data={'T':221,'ok':True,'servo_ids':list(range(11,18)),
            'positions':[2047,1695,2397,2942,1555,2048,2044],
            'velocities':[0]*7,'oldest_age_us':7043}
        self.m.response(self.data,self.c,0)

    def test_base_only_measured_residual(self):
        values=self.m.single_target(0,90,.1)
        raw=self.m.raw_target(values)
        self.assertEqual(raw[1:],(1695,2399,2942,1555,2048,2044))
        self.assertEqual(raw[0],1023)

    def test_stale_moving_and_excess_offset(self):
        with self.assertRaises(ValueError): self.m.single_target(0,90,1)
        self.data['velocities'][0]=51
        with self.assertRaises(ValueError): self.m.single_target(0,90,.1)
        self.data['velocities'][0]=0;self.data['positions'][2]+=3
        # +1 offset remains in small correction envelope.
        self.m.single_target(0,90,.1)
        self.data['positions'][2]+=3
        with self.assertRaises(ValueError): self.m.single_target(0,90,.1)

    def test_verified_snapshot_changed_cancels(self):
        values=self.m.single_target(0,90,.1)
        self.m.values=values;self.m.single_joint=0
        self.data['positions'][3]+=3
        with self.assertRaises(ValueError): self.m.check_single_target(.2)

    def test_resume_must_be_new_goal(self):
        values=(0,0,90,0,0,90)
        self.m.state='STOPPED_HOLD';self.m.last_target=self.m.raw_target(values)
        with self.assertRaises(ValueError):self.m.start('move',values,self.c,.1,resume=True)
        self.m.start('move',(10,0,90,0,0,90),self.c,.1,resume=True)
        self.assertEqual(self.m.phase,'PRECHECK')
