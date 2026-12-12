"""Four independent output shafts, normalized controls and source parity checks."""
from math import hypot, sqrt
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import mujoco as mj
import numpy as np
from arena.cart import body, DX, DY, RADIUS
from arena.cross_motion import CrossMotion, MAX_EFFORT
from tools.cross_motion_oracle import _template


class TestCrossMotion(unittest.TestCase):
    def test_full_stick_directions(self):
        for command, signs, magnitude in (
                ((1,0,0),(1,1,1,1),.9),
                ((0,1,0),(1,-1,1,-1),.9),
                ((0,0,1),(1,-1,-1,1),1.2*.54)):
            state=CrossMotion()
            for _ in range(180):
                out=state.step(.002,*command,True,False,[0.]*4)
            np.testing.assert_allclose(out.targets,np.asarray(signs)*magnitude/(.07*sqrt(2)))
            self.assertTrue(out.valid)
            self.assertTrue(all(s*t>0 for s,t in zip(signs,out.torques)))
            self.assertLessEqual(max(map(abs,out.torques)),MAX_EFFORT+1e-8)
            at_speed=state.step(.002,*command,True,False,out.targets)
            np.testing.assert_allclose(at_speed.torques,0,atol=1e-9)
            state.reset()
            self.assertEqual(state.step(.002,0,0,0,True,False,[0.]*4).targets,(0.,)*4)

    def test_shared_desaturation_and_braking(self):
        state=CrossMotion()
        hold=state.step(.002,1,0,0,True,True,[2.,-4.,18.,0.])
        self.assertEqual(hold.targets,(0.,)*4)
        self.assertAlmostEqual(hold.torques[2],-MAX_EFFORT)
        self.assertLess(hold.torques[0],0)
        self.assertAlmostEqual(hold.torques[1],-2*hold.torques[0])
        self.assertTrue(hold.limited)
        ramp=state.step(.002,1,1,1,True,False,[0.]*4)
        np.testing.assert_allclose(ramp.velocity,[.006,.006,.012],rtol=1e-9)
        for _ in range(180):
            cruise=state.step(.002,1,1,1,False,False,[0.]*4)
        self.assertAlmostEqual(hypot(*cruise.velocity[:2]),.45)
        self.assertAlmostEqual(cruise.velocity[2],.6)

    def test_nonfinite_feedback_and_commands_clear_state(self):
        state=CrossMotion()
        for dt,x,v in [(.002,2,0.),(.002,float('nan'),0.),(0.,1.,0.),(.002,0,float('inf'))]:
            state.step(.002,1,1,1,True,False,[0.]*4)
            fault=state.step(dt,x,0,0,True,False,[v]*4)
            self.assertFalse(fault.valid)
            self.assertEqual(fault.torques,(0.,)*4)
            self.assertEqual(state.step(.002,0,0,0,True,False,[0.]*4).velocity,(0.,)*3)
        self.assertFalse(state.step(.002,0,0,0,True,False,[0.]*3).valid)
        with self.assertRaises(ValueError):
            CrossMotion(wheel_radius=0)

    def test_reject_modified_source(self):
        with TemporaryDirectory() as folder:
            path=Path(folder)
            (path/'src').mkdir()
            (path/'src/input.cpp').write_text('changed')
            with self.assertRaisesRegex(ValueError,'reviewed'):
                _template(path)

    def test_sample_mujoco_feedback(self):
        # A neutral four-omni test rig. No CAD geometry or external data needed.
        model=mj.MjModel.from_xml_string(
            '<mujoco><compiler angle="radian"/><option timestep=".002" integrator="implicitfast"/>'
            '<worldbody><geom type="plane" size="5 5 .1"/>'+body(0,(0,0,0,0))+'</worldbody></mujoco>')
        indices=[model.body(f'cart_0_wheel{i}').id for i in (1,0,2,3)]
        base=model.body('cart_0').id
        axes=np.array([[-1.,1.,0.],[1.,1.,0.],[-1.,1.,0.],[1.,1.,0.]])/sqrt(2)
        for demand,expected in [((1,0,0),(.45,0,0)),((0,1,0),(0,.45,0)),((0,0,1),(0,0,.60))]:
            data=mj.MjData(model)
            mj.mj_step(model,data,nstep=300)
            loop=CrossMotion(RADIUS,DY,DX)
            for _ in range(430):
                # Body-fixed torque axes projected into each ball joint frame.
                directions=np.einsum('ij,ijk->ik',axes@data.xmat[base].reshape(3,3).T,
                                      data.xmat[indices].reshape(4,3,3))
                rates=data.qvel[6:].reshape(4,4)[[1,0,2,3],1:]
                cmd=loop.step(.002,*demand,False,False,np.einsum('ij,ij->i',directions,rates))
                self.assertTrue(cmd.valid)
                data.qfrc_applied[6:].reshape(4,4)[[1,0,2,3],1:]=directions*np.asarray(cmd.torques)[:,None]
                mj.mj_step(model,data)
            self.assertFalse(any(w.number for w in data.warning))
            np.testing.assert_allclose(data.qvel[[0,1,5]],expected,atol=.02)
            self.assertEqual(np.count_nonzero(data.qfrc_applied[:6]),0)


if __name__=='__main__':
    unittest.main()
