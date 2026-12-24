import unittest
import numpy as np
from scripts.pressure_handoff_working import (
    allocate, pressure_map, reference, reference_jacobian, gravity_compensation, PneumaticLegs)


class PressureTests(unittest.TestCase):
    def test_example(self):
        s,p,d,g,total = reference([0,150000,150000],0,.35,correction=.02)
        self.assertAlmostEqual(float(s.phi),1.34639685154)
        np.testing.assert_allclose(p,150000*np.pi*.0065**2*.013)
        np.testing.assert_allclose(d,.02)
        np.testing.assert_allclose(g,0,atol=1e-12)
        np.testing.assert_allclose(total,p+d)
        self.assertEqual(reference_jacobian(.4,.7)[0].shape,(6,116))

    def test_wrap_and_limits(self):
        s = pressure_map(allocate(1.,-3.1),3.1)
        self.assertAlmostEqual(float(s.theta),2*np.pi-3.1)
        self.assertAlmostEqual(float(s.phi),1.)
        self.assertEqual(float(pressure_map([70000]*3,.8).theta),.8)
        np.testing.assert_equal(pressure_map([-1,0,360000]).pa,[0,0,350000])
        with self.assertRaises(ValueError):
            pressure_map([1,np.nan,3])

    def test_straight_gravity(self):
        _,_,_,g,_ = reference(allocate(.5,np.pi/2),0.,0.)
        np.testing.assert_allclose(g,-.1/30*9.80665*.01*np.cumsum(np.arange(1,30))[::-1])
        side = np.array([1,-1])
        g = gravity_compensation(np.zeros((2,11)),np.zeros(2),side,.025,.01,[1,0,0,0])
        for row in g:
            np.testing.assert_allclose(row,-.01*9.81*.025*np.arange(11,0,-1)**2/2)

    def test_mirror_and_passive_equilibrium(self):
        legs = PneumaticLegs(np.array([1,-1]),.025,0.,0.)
        profile = np.ones((2,11))/11
        pa = np.tile(allocate(1.,0.),(2,1))
        def step(q):
            return legs.step(pa,profile,q,np.zeros(2),[1,0,0,0])[1]
        effort = step(profile*0)
        np.testing.assert_allclose(effort[0],-.1922375)
        np.testing.assert_allclose(effort[1],.1922375)
        np.testing.assert_allclose(step(-legs.side[:,None]*profile),0,atol=1e-12)
