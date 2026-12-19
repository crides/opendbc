from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.volkswagen import mebcan
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, DBC, VolkswagenFlags, VolkswagenSafetyFlags

MQB_EVO = (CAR.VOLKSWAGEN_GOLF_MK8, CAR.SEAT_LEON_MK4, CAR.AUDI_A3_MK4)


@pytest.mark.parametrize("car", MQB_EVO)
@pytest.mark.parametrize("alpha_long", (False, True))
def test_mqbevo_long_follows_the_alpha_toggle(car, alpha_long):
  CP = CarInterface.get_params(car, gen_empty_fingerprint(), [], alpha_long=alpha_long, is_release=False, docs=False)
  assert CP.alphaLongitudinalAvailable
  assert CP.openpilotLongitudinalControl == alpha_long and CP.pcmCruise == (not alpha_long)
  assert bool(CP.safetyConfigs[-1].safetyParam & VolkswagenSafetyFlags.LONG_CONTROL) == alpha_long


def test_meb_long_still_behind_alpha_toggle():
  CP = CarInterface.get_params(CAR.VOLKSWAGEN_ID4_MK1, gen_empty_fingerprint(), [], alpha_long=False, is_release=False, docs=False)
  assert not CP.openpilotLongitudinalControl


def acc_18(car, hold_type, leaving_standstill=False, enabled=True):
  CP = SimpleNamespace(flags=car.config.flags)
  dbc = DBC[car][Bus.pt]
  msg = mebcan.create_acc_accel_control(CANPacker(dbc), 0, CP, 2, enabled, 4., 4., 0., 0., 0.5, mebcan.ACC_CTRL_ACTIVE,
                                        hold_type, False, leaving_standstill, False, 0., False, {})[0]
  parser = CANParser(dbc, [("ACC_18", 0)], 0)
  parser.update([(0, [msg])])
  return parser.vl["ACC_18"]


@pytest.mark.parametrize("car", MQB_EVO)
def test_mqbevo_engine_start_request_on_launch(car):
  assert car.config.flags & VolkswagenFlags.MQB_EVO
  # the MQBevo state machine keeps leaving_standstill (ACC_Anfahren) false while it requests ANFAHREN
  vals = acc_18(car, mebcan.ACC_HMS_RELEASE)
  assert vals["ACC_StartStopp_Info"] == 2 and vals["ACC_Anfahren"] == 0
  assert acc_18(car, mebcan.ACC_HMS_HOLD)["ACC_StartStopp_Info"] == 1
  assert acc_18(car, mebcan.ACC_HMS_RELEASE, enabled=False)["ACC_StartStopp_Info"] == 0


def test_meb_never_requests_engine_start():
  assert acc_18(CAR.VOLKSWAGEN_ID4_MK1, mebcan.ACC_HMS_RELEASE, leaving_standstill=True)["ACC_StartStopp_Info"] == 1
