from types import SimpleNamespace

from opendbc.can import CANDefine
from opendbc.car import DT_CTRL, Bus, structs
from opendbc.car.volkswagen.mebutils import map_speed_to_acc_tempolimit
from opendbc.car.volkswagen.values import DBC, VolkswagenFlags
from opendbc.car.volkswagen.speed_limit_manager import PSD_TYPE_CURV_SPEED
from opendbc.car.common.conversions import Conversions as CV

LongCtrlState = structs.CarControl.Actuators.LongControlState

ACCEL_INACTIVE = 3.01

ACC_CTRL_ERROR    = 6
ACC_CTRL_OVERRIDE = 4
ACC_CTRL_ACTIVE   = 3
ACC_CTRL_ENABLED  = 2
ACC_CTRL_DISABLED = 0

ACC_HMS_RAMP_RELEASE = 5
ACC_HMS_RELEASE      = 4
ACC_HMS_HOLD         = 1
ACC_HMS_NO_REQUEST   = 0

ACC_HUD_ERROR    = 6
ACC_HUD_OVERRIDE = 4
ACC_HUD_ACTIVE   = 3
ACC_HUD_ENABLED  = 2
ACC_HUD_DISABLED = 0


def create_steering_control(packer, bus, apply_curvature, lkas_enabled, power=0):
  values = {
    "Curvature": abs(apply_curvature), # in rad/m
    "Curvature_VZ": 1 if apply_curvature > 0 and lkas_enabled else 0,
    "Power": power if lkas_enabled else 0,
    "RequestStatus": 4 if lkas_enabled else 2,
    "HighSendRate": lkas_enabled,
  }
  return packer.make_can_msg("HCA_03", bus, values)


def create_eps_update(packer, bus, eps_stock_values, ea_simulated_torque):
  values = {s: eps_stock_values[s] for s in [
    "COUNTER",                     # Sync counter value to EPS output
    "EPS_Lenkungstyp",             # EPS rack type
    "EPS_Berechneter_LW",          # Absolute raw steering angle
    "EPS_VZ_BLW",                  # Raw steering angle sign
    "EPS_HCA_Status",              # EPS HCA control status
  ]}

  values.update({
    # Absolute driver torque input and sign, with EA inactivity mitigation
    "EPS_Lenkmoment": abs(ea_simulated_torque),
    "EPS_VZ_Lenkmoment": 1 if ea_simulated_torque < 0 else 0,
  })

  return packer.make_can_msg("LH_EPS_03", bus, values)


def create_blinker_control(packer, bus, ea_hud_stock_values, ea_control_stock_values, left_blinker, right_blinker, hide_error):
  values = {s: ea_hud_stock_values[s] for s in [
    "EA_Texte",
    "ACF_Lampe_Hands_Off",
    "EA_Infotainment_Anf",
    "EA_Tueren_Anf",
    "EA_Innenraumlicht_Anf",
    "zFAS_Warnblinken",
    "STP_Primaeranz",
    "EA_Bremslichtblinken",
    "EA_Blinken",
    "EA_Unknown",
  ]}

  if ea_hud_stock_values["EA_Blinken"] == 0:
    values.update({
      "EA_Blinken": 1 if left_blinker else (2 if right_blinker else ea_hud_stock_values["EA_Blinken"]),
    })

  # hide error when EA function is disabled by error state
  # this is relevant for radar disable (EA error probably because of missing ethernet communication from radar)
  if hide_error and ea_control_stock_values["EA_Funktionsstatus"] in (0, 1, 7, 8): # init, off, rev err, irrev error
    values.update({
      "EA_Texte": 0,
      "EA_Unknown": 1, # in error state: 3
    })

  return packer.make_can_msg("EA_02", bus, values)


def create_lka_hud_control(packer, bus, CP, ldw_stock_values, lat_active, steering_pressed, hud_alert, hud_control, sound_alert):
  display_mode = 1 if lat_active and not (CP.flags & VolkswagenFlags.CLUSTER_NO_TA_LANES) else 0 # travel assist style showing yellow lanes when op is active
  
  values = {}
  if len(ldw_stock_values):
    values = {s: ldw_stock_values[s] for s in [
      "LDW_SW_Warnung_links",   # Blind spot in warning mode on left side due to lane departure
      "LDW_SW_Warnung_rechts",  # Blind spot in warning mode on right side due to lane departure
      "LDW_Seite_DLCTLC",       # Direction of most likely lane departure (left or right)
      "LDW_DLC",                # Lane departure, distance to line crossing
      "LDW_TLC",                # Lane departure, time to line crossing
    ]}

  values.update({
    "LDW_Gong": sound_alert,
    "LDW_Status_LED_gelb": 1 if lat_active and steering_pressed else 0,
    "LDW_Status_LED_gruen": 1 if lat_active and not steering_pressed else 0,
    "LDW_Lernmodus_links": 3 + display_mode if hud_control.leftLaneDepart else 1 + hud_control.leftLaneVisible + display_mode,
    "LDW_Lernmodus_rechts": 3 + display_mode if hud_control.rightLaneDepart else 1 + hud_control.rightLaneVisible + display_mode,
    "LDW_Texte": hud_alert,
  })
  return packer.make_can_msg("LDW_02", bus, values)


def create_acc_buttons_control(packer, bus, gra_stock_values, cancel=False, resume=False, up=False, down=False):
  values = {s: gra_stock_values[s] for s in [
    "GRA_Hauptschalter",           # ACC button, on/off
    "GRA_Typ_Hauptschalter",       # ACC main button type
    "GRA_Codierung",               # ACC button configuration/coding
    "GRA_Tip_Stufe_2",             # unknown related to stalk type
    "GRA_ButtonTypeInfo",          # unknown related to stalk type
  ]}

  values.update({
    "COUNTER": (gra_stock_values["COUNTER"] + 1) % 16,
    "GRA_Abbrechen": cancel,
    "GRA_Tip_Wiederaufnahme": resume or up,
    "GRA_Tip_Setzen": down,
  })

  return packer.make_can_msg("GRA_ACC_01", bus, values)


def create_capacitive_wheel_touch(packer, bus, lat_active, klr_stock_values):
  values = {s: klr_stock_values[s] for s in [
    "COUNTER",
    "KLR_Touchintensitaet_1",
    "KLR_Touchintensitaet_2",
    "KLR_Touchintensitaet_3",
    "KLR_Touchauswertung",
  ]}

  if lat_active:
    values.update({
      "COUNTER": (klr_stock_values["COUNTER"] + 1) % 16,
      "KLR_Touchintensitaet_1": 80,
      "KLR_Touchintensitaet_2": 200,
      "KLR_Touchintensitaet_3": 10,
      "KLR_Touchauswertung": 10,
    })
  return packer.make_can_msg("KLR_01", bus, values)


class MebLongStateMachine:
  HOLD_RELEASE_SPEED = 5 * CV.KPH_TO_MS
  LAUNCH_SPEED = 0.3  # m/s, MQBevo stock holds ANFAHREN until the car is moving (seen 0.26-0.5 m/s)
  # MQBevo: after the hold request the car rolls roughly ACC_Anhalteweg on its own, so send the lead gap
  # minus a margin to keep, picked by personality (leadDistanceBars: 1 aggressive, 2 standard, 3 relaxed)
  STOP_MARGINS = {1: 1.5, 2: 2.0, 3: 2.5}  # m
  STOP_MARGIN_DEFAULT = 2.0  # m
  STOPPING_DISTANCE_MIN = 0.4  # m, smallest value stock sends; 0 causes a hard brake
  STOPPING_DISTANCE_MAX = 3.0  # m, stock never sends more than 1.25
  # MQBevo: start the hold request early so the car finishes the stop itself, like stock (~0.63 m/s)
  HOLD_START_SPEEDS = {1: 0.6, 2: 0.5, 3: 0.4}  # m/s by leadDistanceBars
  HOLD_START_SPEED_DEFAULT = 0.5  # m/s
  HOLD_START_ACCEL = -0.2  # m/s^2, planner must be braking to start an early hold
  HOLD_LEAD_SPEED = 0.5  # m/s, only early-hold behind a lead that is (nearly) stopped
  HOLD_RELEASE_ACCEL = 0.1  # m/s^2, keep an early hold (and don't launch from it) until the planner wants to go
  # MQBevo stock allows the engine auto stop (ACC_StartStopp_Info 0) ~2.2 s into a hold, and withdraws it
  # (1, the engine restarts) as soon as the lead moves off (seen at 1.2-2 m/s), before the hold releases
  ENGINE_STOP_DELAY = 2.2  # s
  ENGINE_RESTART_LEAD_SPEED = 1.0  # m/s
  # ours: ask for the engine (ACC_StartStopp_Info 2) as soon as the lead moves off, not at stock's 1-2 m/s nor at
  # the hold release: the restart then runs while the planner decides to go. A stopped lead reads <0.1 m/s on radar
  ENGINE_START_LEAD_SPEED = 0.2  # m/s, radar reads 0.25 m/s steps: its first step
  ENGINE_START_FRAMES = 2  # updates over it, against a one-off reading
  # an auto-stopped engine takes ~0.2 s from crank to 500 rpm, ~0.3 s to idle (test drives): keep the hold until it runs, so the
  # release never comes without drive torque. Unknown engine speed doesn't wait; nor does a start taking too long
  ENGINE_RUNNING_RPM = 500
  ENGINE_WAIT_MAX = 3.0  # s

  def __init__(self, CP, CCP):
    self.CCP = CCP
    # MQBevo stock: ANFAHREN is held until the car moves (not just until ESP releases the hold),
    # and ACC_Anfahren is never set
    self.mqb_evo = bool(CP.flags & VolkswagenFlags.MQB_EVO)
    self.RAMP_FRAMES = 10 // CCP.ACC_CONTROL_STEP  # 100 ms

    self.disengage_ramp_counter = 0  # always ramp when disengaging

    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.acc_status_vals = {v: k for k, v in can_define.dv['ACC_18']['ACC_Status_ACC'].items()}
    self.acc_hold_type_vals = {v: k for k, v in can_define.dv['ACC_18']['ACC_Anforderung_HMS'].items()}

    self.prev_acc_hold_type = self.acc_hold_type_vals['KEINE_ANFORDERUNG']  # no request
    self.stopping_distance = None  # latched ACC_Anhalteweg for the current hold request
    self.acc_status = self.acc_status_vals['ACC_OFF_HAUPTSCHALTER_AUS']  # last acc status, read by HUD msg
    self.ENGINE_STOP_FRAMES = round(self.ENGINE_STOP_DELAY / (DT_CTRL * CCP.ACC_CONTROL_STEP))
    self.held_frames = 0  # updates spent held at a stop with the lead stopped
    self.engine_stop_allowed = False  # MQBevo: ACC_StartStopp_Info 0, read by create_acc_accel_control
    self.lead_off_frames = 0  # updates held with the lead moving off
    self.ENGINE_WAIT_MAX_FRAMES = round(self.ENGINE_WAIT_MAX / (DT_CTRL * CCP.ACC_CONTROL_STEP))
    self.engine_wait_frames = 0  # updates the release has waited for the engine
    self.waiting_for_engine = False
    self.engine_start_early = False  # MQBevo: ACC_StartStopp_Info 2 before the hold releases, read by create_acc_accel_control

  def _get_acc_status(self, CS, CC) -> int:
    # stateless
    # NOTE: stock TSK and camera goes to 5 on disengage independently which we don't model, but hasn't been shown to fault without it
    if CS.out.accFaulted:
      return self.acc_status_vals['REVERSIBLER_FEHLER_IM_ACC_SYSTEM']
    elif CC.enabled:
      return self.acc_status_vals['ACC_OVERRIDE' if CC.cruiseControl.override else 'ACC_AKTIV_REGELT']
    elif CS.out.cruiseState.available:
      return self.acc_status_vals['ACC_STANDBY']
    else:
      return self.acc_status_vals['ACC_OFF_HAUPTSCHALTER_AUS']  # disabled

  def _early_hold(self, CS, CC, CC_SP) -> bool:
    if not self.mqb_evo:
      return False
    accel = CC.actuators.accel
    if self.prev_acc_hold_type == self.acc_hold_type_vals['HALTEN']:
      # already holding: keep it until the planner asks to accelerate (or we're clearly moving again)
      return accel <= self.HOLD_RELEASE_ACCEL and CS.out.vEgo < self.HOLD_RELEASE_SPEED
    hold_speed = self.HOLD_START_SPEEDS.get(int(CC.hudControl.leadDistanceBars), self.HOLD_START_SPEED_DEFAULT)
    lead = CC_SP.leadOne
    lead_stopped = not lead.status or lead.vLead < self.HOLD_LEAD_SPEED
    return CS.out.vEgo < hold_speed and accel < self.HOLD_START_ACCEL and lead_stopped

  def _get_hold_type(self, CS, CC, CC_SP) -> int:
    # warning: car is reacting to hold mechanic even with long control off
    # HALTEN -> KEINE_ANFORDERUNG causes the car to fault into park, so both branches below put a ramp in
    # between: disengaging always ramps, and while engaged a release ramps until 5 kph
    # NOTE: ANFAHREN faults TSK if the hold manager isn't holding
    # TODO: camera can send 7 on disengage at a stop which we don't fully understand yet
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    # HMS_Status leaves holding as soon as we send anfahren, so keep driving off until we leave standstill
    driving_off = self.prev_acc_hold_type == self.acc_hold_type_vals['ANFAHREN'] and CS.esp_standstill
    starting = CC.actuators.longControlState == LongCtrlState.pid and (CS.esp_hold_confirmation or driving_off)
    if self.mqb_evo:
      # an early hold can confirm before the planner thinks it stopped; only launch when it wants to go
      starting = starting and CC.actuators.accel > self.HOLD_RELEASE_ACCEL
    # MQBevo: from a hold, release only once the engine runs (it may be auto-stopped)
    rpm = getattr(CS, 'engine_rpm', None)
    engine_off = rpm is not None and rpm < self.ENGINE_RUNNING_RPM
    from_hold = self.prev_acc_hold_type == self.acc_hold_type_vals['HALTEN']
    self.waiting_for_engine = (self.mqb_evo and starting and from_hold and engine_off and
                               self.engine_wait_frames < self.ENGINE_WAIT_MAX_FRAMES)
    self.engine_wait_frames = self.engine_wait_frames + 1 if self.waiting_for_engine else 0
    long_active = CC.longActive and not CS.out.accFaulted  # catches it one frame earlier, not sure if needed

    if not long_active:
      # Stock goes to RAMP for as long as TSK_Status is 5 usually, 100ms seems fine to mimic that behavior.
      # Stock stays active for gas press, but we go inactive
      if self.disengage_ramp_counter > 0:
        acc_hold_type = self.acc_hold_type_vals['LOESEN_UEBER_RAMPE']  # ramp
        self.disengage_ramp_counter -= 1
      else:
        acc_hold_type = self.acc_hold_type_vals['KEINE_ANFORDERUNG']  # no request

    else:
      was_engaged = self.disengage_ramp_counter == self.RAMP_FRAMES
      self.disengage_ramp_counter = self.RAMP_FRAMES  # prep ramp if we disengage

      if stopping:
        acc_hold_type = self.acc_hold_type_vals['HALTEN']  # stopping/stopped, allowed at any time
      elif self.waiting_for_engine:
        acc_hold_type = self.acc_hold_type_vals['HALTEN']  # the planner wants to go: keep holding until the engine runs
      elif starting:
        acc_hold_type = self.acc_hold_type_vals['ANFAHREN']  # resume after reaching full stop
      elif (self.mqb_evo and self.prev_acc_hold_type == self.acc_hold_type_vals['ANFAHREN'] and
            CC.actuators.longControlState == LongCtrlState.pid and CS.out.vEgo < self.LAUNCH_SPEED):
        acc_hold_type = self.acc_hold_type_vals['ANFAHREN']  # keep launching until the car actually moves
      elif self._early_hold(CS, CC, CC_SP):
        acc_hold_type = self.acc_hold_type_vals['HALTEN']  # hand the final approach to the car, like stock
      else:
        # After aborting a stop or finishing starting, we need to send RAMP until we hit 5 kph or go long inactive,
        # only if we didn't just re-engage
        releasing = was_engaged and self.prev_acc_hold_type in (self.acc_hold_type_vals['HALTEN'],
                                                                self.acc_hold_type_vals['ANFAHREN'],
                                                                self.acc_hold_type_vals['LOESEN_UEBER_RAMPE'])

        if releasing and CS.out.vEgo < self.HOLD_RELEASE_SPEED:
          acc_hold_type = self.acc_hold_type_vals['LOESEN_UEBER_RAMPE']  # ramp
        else:
          acc_hold_type = self.acc_hold_type_vals['KEINE_ANFORDERUNG']  # no request

    return acc_hold_type

  def _get_stopping_distance(self, CC, CC_SP) -> float:
    lead = CC_SP.leadOne
    if not self.mqb_evo or not lead.status:
      return self.CCP.STOPPING_DISTANCE
    margin = self.STOP_MARGINS.get(int(CC.hudControl.leadDistanceBars), self.STOP_MARGIN_DEFAULT)
    return float(min(max(lead.dRel - margin, self.STOPPING_DISTANCE_MIN), self.STOPPING_DISTANCE_MAX))

  def update(self, CS, CC, CC_SP, accel) -> tuple[float, int, int, bool, bool, float]:
    acc_status = self._get_acc_status(CS, CC)
    acc_hold_type = self._get_hold_type(CS, CC, CC_SP)

    # transition to inactive accel and jerks as soon as we enter ESP standstill
    requesting_hold = acc_hold_type == self.acc_hold_type_vals['HALTEN']
    held = requesting_hold and CS.esp_hold_confirmation
    if not CC.enabled or held:
      accel = self.CCP.ACCEL_INACTIVE

    # hold requested but the car hasn't reached standstill yet
    braking_to_stop = requesting_hold and not CS.esp_hold_confirmation

    # latch the stopping distance when the hold starts, so it doesn't shrink as the car rolls toward the lead
    if braking_to_stop:
      if self.stopping_distance is None:
        self.stopping_distance = self._get_stopping_distance(CC, CC_SP)
    else:
      self.stopping_distance = None
    stopping_distance = self.stopping_distance if self.stopping_distance is not None else self.CCP.STOPPING_DISTANCE

    # MQBevo: allow the engine auto stop once held for a while behind a stopped lead (or none), like stock
    lead = getattr(CC_SP, 'leadOne', None)
    lead_moving = lead is not None and lead.status and lead.vLead > self.ENGINE_RESTART_LEAD_SPEED
    if self.mqb_evo and CC.enabled and held and not lead_moving:
      self.held_frames += 1
    else:
      self.held_frames = 0
    self.engine_stop_allowed = self.held_frames >= self.ENGINE_STOP_FRAMES

    # MQBevo: the lead moving off starts the engine; latched for the rest of the hold, so a dip in its speed can't stop it again
    lead_off = lead is not None and lead.status and lead.vLead > self.ENGINE_START_LEAD_SPEED
    if self.mqb_evo and CC.enabled and held:
      self.lead_off_frames = self.lead_off_frames + 1 if lead_off else (self.lead_off_frames if self.engine_start_early else 0)
    else:
      self.lead_off_frames = 0
    self.engine_start_early = self.lead_off_frames >= self.ENGINE_START_FRAMES or self.waiting_for_engine
    if self.engine_start_early:
      self.held_frames = 0
      self.engine_stop_allowed = False

    # driving off from a hold (drives ACC_Anfahren; MQBevo stock never sets it)
    leaving_standstill = acc_hold_type == self.acc_hold_type_vals['ANFAHREN'] and not self.mqb_evo

    self.prev_acc_hold_type = acc_hold_type
    self.acc_status = acc_status
    return accel, acc_status, acc_hold_type, braking_to_stop, leaving_standstill, stopping_distance


class SunnypilotMebLongStateMachine(MebLongStateMachine):
  """Fork policy layered around the upstream MEB transition state machine."""

  def __init__(self, CP, CCP):
    super().__init__(CP, CCP)
    self.acc_enabled = False

  def reset(self):
    self.disengage_ramp_counter = 0
    self.prev_acc_hold_type = self.acc_hold_type_vals['KEINE_ANFORDERUNG']
    self.acc_status = self.acc_status_vals['ACC_OFF_HAUPTSCHALTER_AUS']
    self.acc_enabled = False

  def update(self, CS, CC, CC_SP, accel) -> tuple[float, int, int, bool, bool, bool, float]:
    # Keep the upstream state machine unchanged except while stock AEB is active.
    self.acc_enabled = CC.enabled and not CS.out.stockAeb
    effective_cc = CC if not CS.out.stockAeb else SimpleNamespace(
      enabled=False, longActive=False, cruiseControl=CC.cruiseControl, actuators=CC.actuators,
      hudControl=CC.hudControl,  # the stopping-distance latch reads the driver's gap bars
    )
    accel, acc_status, acc_hold_type, braking_to_stop, leaving_standstill, stopping_distance = super().update(
      CS, effective_cc, CC_SP, accel,
    )
    held = acc_hold_type == self.acc_hold_type_vals['HALTEN'] and CS.esp_hold_confirmation
    return accel, acc_status, acc_hold_type, braking_to_stop, leaving_standstill, held, stopping_distance


def create_acc_accel_control(packer, bus, CP, acc_type, acc_enabled, upper_jerk, lower_jerk, upper_control_limit, lower_control_limit,
                             accel, acc_control, acc_hold_type, braking_to_stop, leaving_standstill, held, speed,
                             travel_assist_available, acc_18, stopping_distance=None, engine_stop_allowed=False,
                             engine_start_early=False):
  # active longitudinal control disables one pedal driving (regen mode) while using overriding mechnism
  # error mitigation when stopping or stopped: (newer gen cars can be very sensitive)
  # - send 0 m stopping distance for cars in kind of parameterized stopping mode (stopping accel -0.2 seen for those cars)
  # -> this mode is seen for different cars with same firmware radars so could be a coded operational mode
  # - jerk and control limits values set to 0 when fully stopped
  # - set accel to 0 / no stop accel for full stop (seems to be compatible with old (non 0 stop accel) and new gen, because HMS state holds the car anyways)
  # - action bits are emitted only from the state machine's effective hold state
  # "ACC_StartStopp_Info": 2 = engine start mandatory (start request), 1 = auto stop prohibited, 0 = auto stop allowed.
  commands = []

  # ACC_Anhalteweg: when stopping: MEB: values <> 0 the car can execute a hard brake probably if target is too close, MQBEvo: value 0 results in hard brake
  # MQBevo uses CarControllerParams.STOPPING_DISTANCE (1.25 m) unless the state machine latched one
  terminal_rollout = stopping_distance if stopping_distance is not None else (1.25 if CP.flags & VolkswagenFlags.MQB_EVO else 0)

  full_stop_no_start = held and not leaving_standstill

  # MQBevo engine start request while launching from a hold: keyed on the ANFAHREN request, not
  # leaving_standstill, which the MQBevo state machine keeps false (stock never sets ACC_Anfahren);
  # and earlier, held, once the lead moves off (engine_start_early)
  engine_start_request = acc_enabled and (acc_hold_type == ACC_HMS_RELEASE or engine_start_early) and \
                         bool(CP.flags & VolkswagenFlags.MQB_EVO)

  values = acc_18
  values.update({
    "ACC_Typ":                    acc_type,
    "ACC_Status_ACC":             acc_control,
    "ACC_StartStopp_Info":        2 if engine_start_request else (0 if engine_stop_allowed else (1 if acc_enabled else 0)),
    "ACC_Sollbeschleunigung_02":  accel,
    "ACC_zul_Regelabw_unten":     lower_control_limit if acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) and not full_stop_no_start else 0,
    "ACC_zul_Regelabw_oben":      upper_control_limit if acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) and not full_stop_no_start else 0,
    "ACC_neg_Sollbeschl_Grad_02": lower_jerk if acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) and not full_stop_no_start else 0,
    "ACC_pos_Sollbeschl_Grad_02": upper_jerk if acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) and not full_stop_no_start else 0,
    "ACC_Anfahren":               leaving_standstill,
    "ACC_Anhalten":               braking_to_stop,
    "ACC_Anhalteweg":             terminal_rollout if braking_to_stop else 20.46,
    "ACC_Anforderung_HMS":        acc_hold_type,
    "ACC_AKTIV_regelt":           1 if acc_control == ACC_CTRL_ACTIVE else 0,
    "Speed":                      speed,
  })

  if CP.flags & VolkswagenFlags.MEB_GEN2:
    values.update({
      "SET_ME_0x2FE": 0x2FE, # unclear if neccessary
    })

  commands.append(packer.make_can_msg("ACC_18", bus, values))

  if travel_assist_available:
    # satisfy car to prevent errors when pressing Travel Assist Button
    values_ta = {
       "Travel_Assist_Status":    4 if acc_enabled else 2,
       "Travel_Assist_Request":   0,
       "Travel_Assist_Available": 1,
    }

    commands.append(packer.make_can_msg("TA_01", bus, values_ta))

  return commands


def get_acc_hud_event(acc_hud_control, esp_hold, speed_limit_predicative, speed_limit_predicative_type, speed_limit):
  acc_event = 0
  
  if esp_hold and acc_hud_control == ACC_HUD_ACTIVE:
    acc_event = 3 # acc ready message at standstill
  elif acc_hud_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) and speed_limit_predicative:
    if speed_limit_predicative_type == PSD_TYPE_CURV_SPEED:
      acc_event = 6 # acc limited by curve (predicative)
    else:
      acc_event = 4 # acc limited by speed limit by nav (predicative)
  elif acc_hud_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) and speed_limit:
    acc_event = 5 # acc limited by speed limit by camera (recently detected)

  return acc_event
  

def get_desired_gap(distance_bars, desired_gap, current_gap_signal):
  # mapping desired gap to correct signal of corresponding distance bar
  gap = 0
  
  if distance_bars == current_gap_signal:
    gap = desired_gap 

  return gap


def create_acc_hud_control(packer, bus, acc_control, set_speed, lead_visible, distance_bars, show_distance_bars, esp_hold, distance, desired_gap, fcw_alert, acc_event, speed_limit, acc_19):

  values = acc_19
  values.update({
    "ACC_Status_ACC":                acc_control,
    "ACC_Tempolimit":                map_speed_to_acc_tempolimit(speed_limit) if acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # display speed limits (message type defined by ACC_Events)
    "ACC_Wunschgeschw_02":           set_speed if set_speed < 250 else 327.36,
    "ACC_Gesetzte_Zeitluecke":       distance_bars, # 5 distance bars available (3 are used by OP)
    "ACC_Display_Prio":              0 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 1, # probably keeping warning in front
    "ACC_Optischer_Fahrerhinweis":   1 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # enables optical warning
    "ACC_Akustischer_Fahrerhinweis": 3 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # enables sound warning
    "ACC_Texte_Zusatzanz_02":        11 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # type of warning: Break!
    "ACC_Abstandsindex_02":          569, # seems to be default for MEB but is not static in every case
    "ACC_EGO_Fahrzeug":              2 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else (1 if acc_control == ACC_HUD_ACTIVE else 0), # red car warn symbol for fcw
    "Lead_Type_Detected":            1 if lead_visible else 0, # object should be displayed
    "Lead_Type":                     3 if lead_visible else 0, # displaying a car
    "Lead_Distance":                 distance if lead_visible else 0, # hud distance of object
    "ACC_Enabled":                   1 if acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0,
    "ACC_Standby_Override":          1 if acc_control != ACC_HUD_ACTIVE else 0,
    "Street_Color":                  1 if acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # light grey (1) or dark (0) street
    "Lead_Brightness":               3 if acc_control == ACC_HUD_ACTIVE else 0, # object shows in colour
    "ACC_Events":                    acc_event, # e.g. pACC Events
    "ACC_Event_Wunschgeschw":        speed_limit * CV.MS_TO_KPH, # this speed is shown for curve event speeds, not for speed signs (speed signs in "ACC_Tempolimit")
    "Zeitluecke_1":                  get_desired_gap(distance_bars, desired_gap, 1), # desired distance to lead object for distance bar 1
    "Zeitluecke_2":                  get_desired_gap(distance_bars, desired_gap, 2), # desired distance to lead object for distance bar 2
    "Zeitluecke_3":                  get_desired_gap(distance_bars, desired_gap, 3), # desired distance to lead object for distance bar 3
    "Zeitluecke_4":                  get_desired_gap(distance_bars, desired_gap, 4), # desired distance to lead object for distance bar 4
    "Zeitluecke_5":                  get_desired_gap(distance_bars, desired_gap, 5), # desired distance to lead object for distance bar 5
    "Zeitluecke_Farbe":              1 if acc_control in (ACC_HUD_ENABLED, ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # yellow (1) or white (0) time gap
    "ACC_Anzeige_Zeitluecke":        show_distance_bars if acc_control != ACC_HUD_DISABLED else 0, # show distance bar selection
    # "SET_ME_0X1":                    0x1,    # unknown
    # "SET_ME_0X6A":                   0x6A,   # unknown
    # "SET_ME_0XFFFF":                 0xFFFF, # unknown
    # "SET_ME_0X7FFF":                 0x7FFF, # unknown
  })

  return packer.make_can_msg("ACC_19", bus, values)


def create_aeb_control(packer, bus, CP):
  # default inactive values basically present for every plattform (MEB Gen 1/2, MQBevo Gen 1)

  values = {
    "AWV_Unavailable":    0,
    "SET_ME_63":          63,
    "SET_ME_30":          30,
    "Timer_SET_ME_254":   254,
    "Speed_SET_ME_254":   254,
    "Accel_SET_ME_1023":  1023,
    "Timer_2_SET_ME_255": 255,
    "Timer_3_SET_ME_126": 126,
    "SET_ME_15":          15,
    "SET_ME_2":           2,
  }

  if CP.flags & VolkswagenFlags.MQB_EVO:
    values.update({
      "SET_ME_1": 1,
    })
  
  return packer.make_can_msg("AWV_03", bus, values)


def create_aeb_hud(packer, bus, disabled):
  values = {
    "AWV_Enabled":  not disabled, # displays aeb disabled
    "AWV_Init":     1, # displays not initialized white icon
    "SET_ME_1":     1,
    "SET_ME_511":   511,
  }
  
  return packer.make_can_msg("MEB_AWV_01", bus, values)


def create_radar_objects(packer, bus):
  # create empty dummy signal
  values = {}
  return packer.make_can_msg("Strukturen_01", bus, values)
