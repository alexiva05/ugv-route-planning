"""Pure Python actuator boundary and fake USD integration tests."""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"src"))
from ugv_route_planning.drive import (
    DifferentialDrive, DriveProfile, MemoryTrackBackend, MotionCommand, TrackCommand,
    STAGE3_PROFILE, ZERO_MOTION, ZERO_TRACKS,
)
from ugv_route_planning.drive.physx_backend import PhysxSurfaceVelocityBackend


class DriveTests(unittest.TestCase):
    def setUp(self):
        self.backend = MemoryTrackBackend()
        self.drive = DifferentialDrive(self.backend)

    def test_forward_and_reverse_mapping(self):
        for value in (0.225, -0.225):
            d = DifferentialDrive(MemoryTrackBackend())
            tracks = d.step(MotionCommand(value, 0), 1.0)
            self.assertEqual(tracks, TrackCommand(value, value))

    def test_left_and_right_turn_mapping(self):
        for yaw, sign in ((0.375, 1), (-0.375, -1)):
            d = DifferentialDrive(MemoryTrackBackend())
            tracks = d.step(MotionCommand(0, yaw), 1.0)
            self.assertAlmostEqual(tracks.pos_x_mps, sign*.15)
            self.assertAlmostEqual(tracks.neg_x_mps, -sign*.15)

    def test_combined_arc_matches_calibrated_profile(self):
        tracks = self.drive.step(MotionCommand(.225, .375), 1.0)
        self.assertAlmostEqual(tracks.pos_x_mps, .375)
        self.assertAlmostEqual(tracks.neg_x_mps, .075)
        self.assertEqual(self.backend.last, tracks)

    def test_command_saturation(self):
        tracks = self.drive.step(MotionCommand(100, -100), 2)
        self.assertEqual(self.drive.current, MotionCommand(.225, -.375))
        self.assertAlmostEqual(tracks.pos_x_mps, .075)
        self.assertAlmostEqual(tracks.neg_x_mps, .375)

    def test_ramp_and_reversal(self):
        self.drive.step(MotionCommand(.225,.375), .1)
        self.assertEqual(self.drive.current, MotionCommand(.025,.05))
        # A reversal respects the same bounded slew as acceleration.
        self.drive.step(MotionCommand(-.225,-.375), .1)
        self.assertEqual(self.drive.current, ZERO_MOTION)

    def test_immediate_stop_bypasses_ramp(self):
        self.drive.step(MotionCommand(.225,.375), 1.0)
        self.assertEqual(self.drive.stop(), ZERO_TRACKS)
        self.assertEqual(self.backend.last, ZERO_TRACKS)
        self.assertEqual(self.drive.current, ZERO_MOTION)

    def test_invalid_profiles_and_commands(self):
        for value in (float("nan"),float("inf"),-float("inf")):
            with self.assertRaises(ValueError):
                MotionCommand(value,0)
            with self.assertRaises(ValueError):
                MotionCommand(0,value)
            with self.assertRaises(ValueError):
                TrackCommand(value,0)
        for value in (0,-1,float("nan"),float("inf")):
            with self.assertRaises(ValueError):
                DriveProfile(track_spacing_m=value)

    def test_invalid_dt_latches_and_zeros(self):
        self.drive.step(MotionCommand(.1,0), 1)
        for dt in (0,-1,float("nan"),float("inf")):
            with self.assertRaises(ValueError):
                self.drive.step(MotionCommand(.2,0),dt)
            self.assertTrue(self.drive.faulted)
            self.assertEqual(self.backend.last,ZERO_TRACKS)
            self.assertEqual(self.drive.current,ZERO_MOTION)
            with self.assertRaises(RuntimeError):
                self.drive.step(MotionCommand(.2,0),.1)
            self.drive.stop()
            self.assertFalse(self.drive.faulted)

    def test_legacy_mixer_and_slew_equivalence(self):
        # Independent historical formula, deterministic sequence.
        rng = random.Random(42)
        forward = yaw = 0.0
        dt = 1/60
        for _ in range(1000):
            v, w = rng.uniform(-.225,.225), rng.uniform(-.375,.375)
            forward += min(.25*dt,max(-.25*dt,v-forward))
            yaw += min(.5*dt,max(-.5*dt,w-yaw))
            actual = self.drive.step(MotionCommand(v,w),dt)
            self.assertEqual(actual,TrackCommand(forward+.4*yaw,forward-.4*yaw))
        self.assertEqual(self.drive.current,MotionCommand(forward,yaw))

    def test_profile_is_customizable(self):
        drive = DifferentialDrive(self.backend,DriveProfile(track_spacing_m=1.2))
        tracks = drive.step(MotionCommand(0,.375),1)
        self.assertAlmostEqual(tracks.pos_x_mps,.225)
        self.assertAlmostEqual(tracks.neg_x_mps,-.225)


class FakeAttribute:
    def __init__(self):
        self.values = []
        self.fail_next = False
        self.fail_always = False

    def Set(self, value):
        self.values.append(tuple(value))
        if self.fail_next:
            self.fail_next = False
            return False
        return not self.fail_always


class PhysxAdapterTests(unittest.TestCase):
    def setUp(self):
        self.pos, self.neg = FakeAttribute(), FakeAttribute()
        self.backend = PhysxSurfaceVelocityBackend({"PosX":self.pos,"NegX":self.neg},
                                                   lambda x,y,z: (x,y,z))
        self.drive = DifferentialDrive(self.backend)

    def test_writes_local_y_to_both_attributes(self):
        targets = self.drive.step(MotionCommand(.225,.375),1)
        self.assertEqual(self.pos.values[-1],(0,targets.pos_x_mps,0))
        self.assertEqual(self.neg.values[-1],(0,targets.neg_x_mps,0))
        self.drive.stop()
        self.assertEqual(self.pos.values[-1],(0,0,0))
        self.assertEqual(self.neg.values[-1],(0,0,0))

    def test_rejects_missing_track(self):
        with self.assertRaises(ValueError):
            PhysxSurfaceVelocityBackend({"PosX": self.pos},tuple)

    def test_partial_write_attempts_both_and_fails_safe(self):
        self.pos.fail_next = True
        with self.assertRaisesRegex(RuntimeError,"PosX"):
            self.drive.step(MotionCommand(.225,0),1)
        self.assertEqual(len(self.neg.values),2)
        self.assertEqual(self.pos.values[-1],(0,0,0))
        self.assertEqual(self.neg.values[-1],(0,0,0))
        self.assertTrue(self.drive.faulted)
        self.assertEqual(self.drive.current,ZERO_MOTION)
        self.drive.stop()
        self.assertFalse(self.drive.faulted)

    def test_persistent_failure_is_not_reported_as_success(self):
        self.neg.fail_always = True
        with self.assertRaisesRegex(RuntimeError,"zero command also failed"):
            self.drive.step(MotionCommand(.225,0),1)
        self.assertTrue(self.drive.faulted)
        with self.assertRaises(RuntimeError):
            self.drive.stop()
        self.assertTrue(self.drive.faulted)
        self.neg.fail_always = False
        self.drive.stop()
        self.assertFalse(self.drive.faulted)


if __name__ == "__main__":
    unittest.main()
