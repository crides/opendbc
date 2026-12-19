"""MQBevo fixes from the ic-1.0 test drives: the distance rocker, the engine auto stop at a hold."""
from types import SimpleNamespace
import unittest

from opendbc.car import structs
from opendbc.car.volkswagen import mebcan
from opendbc.car.volkswagen.values import CAR, CarControllerParams
from opendbc.car.volkswagen.tests import test_meb_long_state as _long_state

# the long state tests' builders, without collecting their TestCase a second time
H = SimpleNamespace(**{name: getattr(_long_state.TestMebLongStateMachine, name)
                       for name in ('make_state_machine', 'make_car_state', 'make_car_control', 'make_car_control_sp')})

LongCtrlState = structs.CarControl.Actuators.LongControlState
GapAdjust = structs.CarState.ButtonEvent.Type.gapAdjustCruise


class TestDistanceRocker(unittest.TestCase):
  def test_both_rocker_directions_are_a_gap_press(self):
    CP = SimpleNamespace(carFingerprint=CAR.VOLKSWAGEN_GOLF_MK8, flags=CAR.VOLKSWAGEN_GOLF_MK8.config.flags)
    ccp = CarControllerParams(CP)
    for buttons in (ccp.BUTTONS, ccp.BUTTONS_ALT):
      gap = next(b for b in buttons if b.event_type == GapAdjust)
      self.assertEqual(gap.can_msg, "GRA_Verstellung_Zeitluecke")
      for value in (1, 2, 3):
        self.assertIn(value, gap.values)
      self.assertNotIn(0, gap.values)


class TestEngineAutoStop(unittest.TestCase):
  def held_updates(self, state, n, lead_v=0.0, enabled=True):
    CS = H.make_car_state(v_ego=0.0, esp_hold=True, esp_standstill=True)
    CC = H.make_car_control(enabled=enabled, long_active=enabled, long_state=LongCtrlState.stopping, accel=-0.5)
    CC_SP = H.make_car_control_sp(lead_status=True, lead_v=lead_v, lead_drel=4.0)
    for _ in range(n):
      state.update(CS, CC, CC_SP, -0.5)
    return state.engine_stop_allowed

  def test_mqbevo_allows_the_auto_stop_after_the_delay(self):
    state = H.make_state_machine(CAR.VOLKSWAGEN_GOLF_MK8)
    self.assertFalse(self.held_updates(state, state.ENGINE_STOP_FRAMES - 1))
    self.assertTrue(self.held_updates(state, 1))

  def test_a_lead_moving_off_withdraws_it_and_restarts_the_wait(self):
    state = H.make_state_machine(CAR.VOLKSWAGEN_GOLF_MK8)
    self.assertTrue(self.held_updates(state, state.ENGINE_STOP_FRAMES))
    self.assertFalse(self.held_updates(state, 1, lead_v=1.5))
    self.assertFalse(self.held_updates(state, state.ENGINE_STOP_FRAMES - 1))

  def test_the_lead_moving_off_starts_the_engine_before_the_release(self):
    state = H.make_state_machine(CAR.VOLKSWAGEN_GOLF_MK8)
    self.assertTrue(self.held_updates(state, state.ENGINE_STOP_FRAMES))
    self.assertFalse(state.engine_start_early)
    self.held_updates(state, 1, lead_v=0.1)  # radar jitter on a stopped lead: nothing
    self.assertFalse(state.engine_start_early)
    self.held_updates(state, 1, lead_v=0.25)  # one reading: debounced
    self.assertFalse(state.engine_start_early)
    self.assertFalse(self.held_updates(state, 1, lead_v=0.25))
    self.assertTrue(state.engine_start_early)
    # latched while held, even if the lead's speed dips again
    self.assertFalse(self.held_updates(state, 5, lead_v=0.0))
    self.assertTrue(state.engine_start_early)
    # the hold ends: the release's own request takes over
    self.held_updates(state, 1, enabled=False)
    self.assertFalse(state.engine_start_early)

  def test_meb_never_starts_it_early(self):
    state = H.make_state_machine(CAR.VOLKSWAGEN_ID3_MK1)
    self.held_updates(state, 10, lead_v=2.0)
    self.assertFalse(state.engine_start_early)

  def launch(self, state, rpm, n=1):
    """Held at a stop, the planner wanting to go: the hold types sent."""
    CS = H.make_car_state(v_ego=0.0, esp_hold=True, esp_standstill=True)
    CS.engine_rpm = rpm
    CC = H.make_car_control(long_state=LongCtrlState.pid, accel=1.0)
    CC_SP = H.make_car_control_sp(lead_status=True, lead_v=1.0, lead_drel=4.0)
    return [state.update(CS, CC, CC_SP, 1.0)[2] for _ in range(n)]

  def hold(self, state):
    self.held_updates(state, 3)
    self.assertEqual(state.prev_acc_hold_type, mebcan.ACC_HMS_HOLD)

  def test_the_release_waits_for_an_auto_stopped_engine(self):
    state = H.make_state_machine(CAR.VOLKSWAGEN_GOLF_MK8)
    self.hold(state)
    self.assertEqual(self.launch(state, 0.0, 10), [mebcan.ACC_HMS_HOLD] * 10)
    self.assertTrue(state.engine_start_early)  # the engine start goes out meanwhile
    self.assertEqual(self.launch(state, 300.0), [mebcan.ACC_HMS_HOLD])  # cranking
    self.assertEqual(self.launch(state, 800.0), [mebcan.ACC_HMS_RELEASE])

  def test_a_running_engine_or_unknown_speed_doesnt_wait(self):
    for rpm in (800.0, None):
      state = H.make_state_machine(CAR.VOLKSWAGEN_GOLF_MK8)
      self.hold(state)
      self.assertEqual(self.launch(state, rpm), [mebcan.ACC_HMS_RELEASE], rpm)

  def test_a_start_taking_too_long_releases_anyway(self):
    state = H.make_state_machine(CAR.VOLKSWAGEN_GOLF_MK8)
    self.hold(state)
    types = self.launch(state, 0.0, state.ENGINE_WAIT_MAX_FRAMES + 1)
    self.assertEqual(types[:-1], [mebcan.ACC_HMS_HOLD] * state.ENGINE_WAIT_MAX_FRAMES)
    self.assertEqual(types[-1], mebcan.ACC_HMS_RELEASE)

  def test_meb_never_waits(self):
    state = H.make_state_machine(CAR.VOLKSWAGEN_ID3_MK1)
    self.hold(state)
    self.assertNotEqual(self.launch(state, 0.0), [mebcan.ACC_HMS_HOLD])

  def test_meb_never_allows_it(self):
    state = H.make_state_machine(CAR.VOLKSWAGEN_ID3_MK1)
    self.assertFalse(self.held_updates(state, 10 * state.ENGINE_STOP_FRAMES))

  def test_start_stop_info_values(self):
    from opendbc.can import CANPacker
    from opendbc.car import Bus
    from opendbc.car.volkswagen.values import DBC
    CP = SimpleNamespace(carFingerprint=CAR.VOLKSWAGEN_GOLF_MK8, flags=CAR.VOLKSWAGEN_GOLF_MK8.config.flags)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])

    def info(hold_type, stop_allowed, start_early=False):
      (addr, dat, bus), *_ = mebcan.create_acc_accel_control(packer, 0, CP, 0, True, 0, 0, 0, 0, 0.0, mebcan.ACC_CTRL_ACTIVE, hold_type,
                                                             False, False, True, 0.0, False, {}, engine_stop_allowed=stop_allowed,
                                                             engine_start_early=start_early)
      from opendbc.can.dbc import DBC as D
      sig = next(m for m in D(DBC[CP.carFingerprint][Bus.pt]).msgs.values() if m.address == addr).sigs["ACC_StartStopp_Info"]
      return sig.get_raw_value(dat)
    self.assertEqual(info(mebcan.ACC_HMS_HOLD, False), 1)
    self.assertEqual(info(mebcan.ACC_HMS_HOLD, True), 0)
    self.assertEqual(info(mebcan.ACC_HMS_RELEASE, False), 2)
    self.assertEqual(info(mebcan.ACC_HMS_HOLD, False, start_early=True), 2)
