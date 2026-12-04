"""StateProvider tests; runnable with unittest or pytest, no AirSim server."""

import math
import unittest
from types import SimpleNamespace as NS

from coordination.coordinate_transform import (
    CoordinateTransformer, CoordinateTransformValidation, VehicleTransformCheck,
    yaw_rotation_matrix,
)
from coordination.state_provider import StateProvider
from models.vehicle_state import VehicleState


class Clock:
    def __init__(self):
        self.now = 10.0

    def __call__(self):
        return self.now


class Reader:
    def __init__(self, state=None, error=None, clock=None, delay=0):
        self.state, self.error, self.clock, self.delay = state, error, clock, delay

    def read(self):
        if self.clock:
            self.clock.now += self.delay
        if self.error:
            raise self.error
        return self.state


class SequenceReader:
    def __init__(self, samples, *, clock=None, delay=0):
        self.samples = iter(samples)
        self.calls = 0
        self.clock, self.delay = clock, delay

    def read(self):
        self.calls += 1
        if self.clock:
            self.clock.now += self.delay
        sample = next(self.samples)
        if isinstance(sample, Exception):
            raise sample
        return sample


def state(timestamp=1, position=(1, 2, -3), velocity=(1, 0, 0), ready=True):
    return VehicleState(position_ned_m=list(position), linear_velocity_ned_mps=list(velocity),
                        timestamp=timestamp, ready=ready)


def provider(count=2, *, clock=None, readers=None, rotations=None, max_age_s=0.5, max_skew_s=0.5):
    clock = clock or Clock()
    offsets = {f"Drone{i}": (10*i, 0, 0) for i in range(1, count+1)}
    tf = CoordinateTransformer(offsets, rotations=rotations)
    tf._validated = True  # Fake validation report; integration test uses validate().
    tf._last_validation = CoordinateTransformValidation(
        validated=True, vehicles={name: VehicleTransformCheck(name, ok=True) for name in offsets}
    )
    readers = readers or {name: Reader(state(timestamp=i)) for i, name in enumerate(offsets, 1)}
    return StateProvider(readers, tf, clock=clock, max_age_s=max_age_s, max_skew_s=max_skew_s,
                         sleep=lambda seconds: setattr(clock, 'now', clock.now + seconds)), clock


class StateProviderTests(unittest.TestCase):
    def test_one_to_five(self):
        for count in range(1, 6):
            p, _ = provider(count)
            snap = p.get_snapshot()
            self.assertTrue(snap.collection_complete)
            self.assertEqual(len(snap.states), count)
            self.assertEqual(len(p.get_neighbor_states("Drone1")), count-1)
            self.assertEqual(snap.states["Drone1"].position_ned_m, [11.0, 2.0, -3.0])

    def test_failed_and_invalid_reader(self):
        readers = {"Drone1": Reader(state()), "Drone2": Reader(error=OSError("rpc down"))}
        p, _ = provider(readers=readers)
        snap = p.get_snapshot()
        self.assertFalse(snap.collection_complete)
        self.assertEqual(set(snap.states), {"Drone1"})
        self.assertIn("rpc down", snap.errors["Drone2"])
        readers["Drone2"].error = None
        readers["Drone2"].state = state(timestamp=2, ready=False)
        self.assertIn("not ready", p.get_snapshot().errors["Drone2"])

    def test_nonfinite_and_repeated_timestamp(self):
        readers = {"Drone1": Reader(state()), "Drone2": Reader(state(timestamp=2, velocity=(math.nan, 0, 0)))}
        p, _ = provider(readers=readers)
        self.assertIn("finite", p.get_snapshot().errors["Drone2"])
        readers["Drone2"].state = state(timestamp=2)
        self.assertTrue(p.get_snapshot().collection_complete is False)  # Drone1 repeated
        self.assertIn("did not advance", p.get_snapshot().errors["Drone1"])

    def test_rotation_and_attitude(self):
        p, _ = provider(1, rotations={"Drone1": yaw_rotation_matrix(math.pi/2)})
        result = p.get_snapshot().states["Drone1"]
        self.assertAlmostEqual(result.position_ned_m[0], 8.0)
        self.assertAlmostEqual(result.position_ned_m[1], 1.0)
        self.assertAlmostEqual(result.linear_velocity_ned_mps[1], 1.0)
        self.assertAlmostEqual(result.yaw_rad, math.pi/2)

    def test_duplicate_uses_one_new_read_without_rewriting_observation(self):
        clock = Clock()
        reader = SequenceReader([state(1), state(1), state(2, position=(7, 2, -3))],
                                clock=clock, delay=.05)
        p, _ = provider(1, readers={"Drone1": reader}, clock=clock)
        p.get_snapshot()
        result = p.get_snapshot()
        self.assertTrue(result.collection_complete)
        self.assertEqual(reader.calls, 3)
        self.assertEqual(result.states["Drone1"].timestamp, 2)
        self.assertEqual(result.states["Drone1"].position_ned_m, [17., 2., -3.])
        self.assertAlmostEqual(result.read_duration_s["Drone1"], .105)
        self.assertEqual(result.acquired_at["Drone1"], clock.now)
        clock.now += .501
        self.assertIsNone(p.get_vehicle_state("Drone1"))

    def test_frozen_and_regressed_samples_fail_closed(self):
        for samples, calls in (([state(2)] * 8, 8),
                               ([state(2), state(1)], 2),
                               ([state(2), state(2), state(1)], 3)):
            with self.subTest(samples=samples):
                reader = SequenceReader(samples)
                p, _ = provider(1, readers={"Drone1": reader})
                p.get_snapshot()
                result = p.get_snapshot()
                self.assertFalse(result.collection_complete)
                self.assertNotIn("Drone1", result.states)
                self.assertIn("did not advance", result.errors["Drone1"])
                self.assertEqual(reader.calls, calls)
                self.assertEqual(p._last_raw_timestamp["Drone1"], 2)

    def test_no_retry_when_collection_budget_is_consumed(self):
        clock = Clock()
        reader = SequenceReader([state(1), state(1)], clock=clock, delay=.51)
        p, _ = provider(1, readers={"Drone1": reader}, clock=clock)
        p.get_snapshot()
        result = p.get_snapshot()
        self.assertEqual(reader.calls, 2)
        self.assertIn("did not advance", result.errors["Drone1"])

    def test_slow_retry_does_not_extend_collection_budget(self):
        clock = Clock()
        reader = SequenceReader([state(1), state(1), state(2)], clock=clock, delay=.26)
        p, _ = provider(1, readers={"Drone1": reader}, clock=clock)
        p.get_snapshot()
        result = p.get_snapshot()
        self.assertEqual(reader.calls, 3)
        self.assertIn("retry exceeded collection budget", result.errors["Drone1"])
        self.assertNotIn("Drone1", result.states)
        self.assertEqual(p._last_raw_timestamp["Drone1"], 1)

    def test_invalid_retry_and_rpc_failure_are_not_published(self):
        for sample, error in ((state(2, ready=False), "not ready"),
                              (state(2, velocity=(math.nan, 0, 0)), "finite"),
                              (OSError("retry rpc failed"), "retry rpc failed")):
            with self.subTest(error=error):
                reader = SequenceReader([state(1), state(1), sample])
                p, _ = provider(1, readers={"Drone1": reader})
                p.get_snapshot()
                result = p.get_snapshot()
                self.assertIn(error, result.errors["Drone1"])
                self.assertNotIn("Drone1", result.states)
                self.assertEqual(p._last_raw_timestamp["Drone1"], 1)

    def test_retry_does_not_bypass_simulation_skew_check(self):
        readers = {"Drone1": SequenceReader([state(1), state(1), state(2_000_000_001)]),
                   "Drone2": SequenceReader([state(1), state(2)])}
        p, _ = provider(readers=readers)
        p.get_snapshot()
        result = p.get_snapshot()
        self.assertFalse(result.collection_complete)
        self.assertFalse(result.states)
        self.assertIn("time skew", result.errors["Drone1"])

    def test_same_simulator_tick_can_advance_on_a_later_paced_real_read(self):
        clock = Clock()
        reader = SequenceReader([state(1), state(1), state(1), state(2)], clock=clock)
        p, _ = provider(1, readers={"Drone1": reader}, clock=clock)
        p.get_snapshot()
        result = p.get_snapshot()
        self.assertTrue(result.collection_complete)
        self.assertEqual(reader.calls, 4)
        self.assertEqual(result.states['Drone1'].timestamp, 2)
        self.assertAlmostEqual(result.collection_duration, .015)

    def test_frozen_reads_are_paced_and_bounded(self):
        clock = Clock()
        reader = SequenceReader([state(1)] * 8, clock=clock)
        p, _ = provider(1, readers={"Drone1": reader}, clock=clock)
        p.get_snapshot()
        result = p.get_snapshot()
        self.assertFalse(result.collection_complete)
        self.assertEqual(reader.calls, 8)
        self.assertAlmostEqual(result.collection_duration, .315)
        self.assertEqual(p._last_raw_timestamp['Drone1'], 1)
        self.assertIsNone(p.get_vehicle_state('Drone1'))

    def test_sleep_overshoot_cannot_start_a_read_after_deadline(self):
        clock = Clock()
        reader = SequenceReader([state(1), state(1)], clock=clock)
        p, _ = provider(1, readers={"Drone1": reader}, clock=clock)
        p.get_snapshot()
        p._sleep = lambda seconds: setattr(clock, 'now', clock.now + .6)
        result = p.get_snapshot()
        self.assertFalse(result.collection_complete)
        self.assertEqual(reader.calls, 2)
        self.assertIn('did not advance', result.errors['Drone1'])

    def test_five_vehicle_tick_pause_can_recover_inside_original_budget(self):
        clock=Clock()
        readers={'Drone1':SequenceReader([state(1)]*6+[state(2)],clock=clock)}
        readers.update({f'Drone{i}':SequenceReader([state(1),state(2)],clock=clock) for i in range(2,6)})
        p,_=provider(5,readers=readers,clock=clock,max_age_s=.6)
        p.get_snapshot();result=p.get_snapshot()
        self.assertTrue(result.collection_complete)
        self.assertAlmostEqual(result.collection_duration,.155)
        self.assertEqual(set(result.states),set(readers))
        self.assertTrue(all(s.timestamp==2 for s in result.states.values()))

    def test_six_reads_still_stop_at_original_short_collection_budget(self):
        clock=Clock();reader=SequenceReader([state(1)]*8,clock=clock)
        p,_=provider(1,readers={'Drone1':reader},clock=clock,max_age_s=.1)
        p.get_snapshot();result=p.get_snapshot()
        self.assertFalse(result.collection_complete)
        self.assertAlmostEqual(result.collection_duration,.075)
        self.assertEqual(reader.calls,6)

    def test_existing_state_reader_adapter(self):
        def vec(values):
            return NS(x_val=values[0], y_val=values[1], z_val=values[2])
        class Client:
            def getMultirotorState(self, vehicle_name):
                kin = NS(position=vec((1, 2, -3)), linear_velocity=vec((1, 0, 0)),
                         angular_velocity=vec((0, 0, 0)), orientation=NS(x_val=0, y_val=0, z_val=0, w_val=1))
                return NS(kinematics_estimated=kin, timestamp=1, ready=True, can_arm=True, landed_state=0)
        class Adapter:
            vehicle_name = "Drone1"
            def get_raw_client(self):
                return Client()
        tf = CoordinateTransformer({"Drone1": (10, 0, 0)})
        tf._validated = True
        tf._last_validation = CoordinateTransformValidation(
            validated=True, vehicles={"Drone1": VehicleTransformCheck("Drone1", ok=True)}
        )
        p = StateProvider.from_adapter(Adapter(), ["Drone1"], tf, euler_converter=lambda q: (0, 0, 0))
        self.assertEqual(p.get_snapshot().states["Drone1"].position_ned_m, [11.0, 2.0, -3.0])


if __name__ == "__main__":
    unittest.main()



def test_optional_acceleration_rotates_to_common_frame_without_translation():
    sample=state()
    sample.linear_acceleration_ned_mps2=[.2,0.,.1]
    p,_=provider(1,readers={'Drone1':Reader(sample)},
                 rotations={'Drone1':yaw_rotation_matrix(math.pi/2)})
    world=p.get_snapshot().states['Drone1']
    assert abs(world.linear_acceleration_ned_mps2[0]) < 1e-10
    assert abs(world.linear_acceleration_ned_mps2[1]-.2) < 1e-10
    assert world.linear_acceleration_ned_mps2[2] == .1
    assert sample.linear_acceleration_ned_mps2 == [.2,0.,.1]
