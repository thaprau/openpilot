from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, TeslaFlagsSP, TeslaSafetyFlagsSP
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.mads.helpers import set_alternative_experience, set_car_specific_params
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP


class TestTeslaScroll(OpenpilotTestCase):
  def test_wheel_hold_configuration(self, mocker):
    cp = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_Y)
    for mads, opt_in, vehicle_bus in ((False, True, False), (True, False, False), (True, True, True), (True, True, False)):
      cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.TESLA_MODEL_Y)
      if vehicle_bus:
        cp_sp.flags |= TeslaFlagsSP.HAS_VEHICLE_BUS.value
      params = mocker.MagicMock()
      params.get_bool.side_effect = {"Mads": mads, "TeslaMadsWheelHold": opt_in}.get
      params.get.return_value = MadsScreenButtonType.OFF
      set_car_specific_params(cp, cp_sp, params)
      expected = mads and opt_in and not vehicle_bus
      assert bool(cp_sp.flags & TeslaFlagsSP.MADS_WHEEL_HOLD) == expected
      assert bool(cp_sp.safetyParam & TeslaSafetyFlagsSP.MADS_WHEEL_HOLD) == expected

  def test_party_wheel_hold(self, mocker):
    fingerprint = gen_empty_fingerprint()
    fingerprint[CANBUS.party] = {0x054: 8, 0x311: 7}
    cp = CarInterface.get_params(CAR.TESLA_MODEL_Y, fingerprint, [], True, False, False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.TESLA_MODEL_Y, fingerprint, [], True, False, False)
    ci = CarInterface(cp, cp_sp)
    sd = mocker.MagicMock(CP=cp, CP_SP=cp_sp, events=Events(), events_sp=EventsSP(), enabled=False, initialized=True)
    sd.params.get_bool.side_effect = lambda key: key in ("Mads", "TeslaMadsWheelHold")
    panda = mocker.MagicMock(safetyModel=structs.CarParams.SafetyModel.tesla, controlsAllowedLateral=False, controlsAllowed=False)
    sd.sm.__getitem__.return_value = [panda]
    sd.sm.updated = {"pandaStates": True}
    sd.sm.valid = {"pandaStates": True}
    mocker.patch("openpilot.sunnypilot.mads.mads.Params", return_value=sd.params)
    set_alternative_experience(cp, cp_sp, sd.params)
    set_car_specific_params(cp, cp_sp, sd.params)
    mads = ModularAssistiveDrivingSystem(sd)
    packer = CANPacker("tesla_model3_party")
    now = 1_000_000_000
    requests = []

    def step(pressed=True, *, gas=20, brake=False, override=False, cruise=1, gear=4, moving=True, dt=100_000_000, skip=None):
      nonlocal now
      now += dt
      signals = {
        "DI_systemStatus": {"DI_accelPedalPos": gas, "DI_gear": gear},
        "DI_speed": {"DI_vehicleSpeed": 50 if moving else 0},
        "ESP_B": {"ESP_vehicleStandstillSts": not moving, "ESP_wheelSpeedsQF": 1},
        "ESP_status": {"ESP_driverBrakeApply": 2 if brake else 1},
        "EPAS3S_sysStatus": {"EPAS3S_handsOnLevel": 3 if override else 0},
        "DI_state": {"DI_cruiseState": cruise},
        "UI_warning": {"scrollWheelPressed": pressed, "buckleStatus": 1},
      }
      frames = [packer.make_can_msg(name, CANBUS.party, values) for name, values in signals.items() if name != skip]
      frames += [packer.make_can_msg(name, CANBUS.autopilot_party, {}) for name in
                 ("SCCM_steeringAngleSensor", "DAS_status", "DAS_steeringControl", "DAS_control")]
      cs, _ = ci.update([(now, frames)])
      requests.extend(b for b in cs.buttonEvents if b.pressed)
      sd.events.clear()
      sd.events_sp.clear()
      mads.update(cs)
      sd.CS_prev = cs
      assert not sd.enabled
      return mads.active

    step(False)  # register the dynamic parsers
    for _ in range(20):
      assert not step()  # startup with button held
    for interrupt in ({"gas": 0}, {"brake": True}, {"override": True}, {"gear": 2}, {"cruise": 2},
                      {"moving": False}, {"dt": 250_000_000}, {"skip": "UI_warning"}):
      assert not step(False)
      for _ in range(12):
        assert not step()
      assert not step(**interrupt)
      for _ in range(20):
        assert not step()
    assert not requests
    assert not step(False)
    for _ in range(20):
      assert not step()
    assert len(requests) == 1
    assert not step(False)
    panda.controlsAllowedLateral = True
    assert not step(False)  # late authorization after release is ignored
    sd.sm.updated["pandaStates"] = False
    for _ in range(16):
      assert not step()
    assert len(requests) == 2
    sd.sm.updated["pandaStates"] = True
    assert step()  # fresh lateral authorization, still held
    for _ in range(20):
      assert step()
    assert len(requests) == 2
    assert step(False)
    for _ in range(18):
      assert step()
    assert len(requests) == 3

  def test_scroll_enable(self, mocker):
    fingerprint = gen_empty_fingerprint()
    fingerprint[CANBUS.party][0x054] = 8
    fingerprint[CANBUS.vehicle] = {0x3DF: 8, 0x3C2: 8}
    car = CAR.TESLA_MODEL_3
    cp = CarInterface.get_params(car, fingerprint, [], False, False, False)
    cp_sp = CarInterface.get_params_sp(cp, car, fingerprint, [], False, False, False)
    assert cp_sp.safetyParam == TeslaSafetyFlagsSP.HAS_VEHICLE_BUS | TeslaSafetyFlagsSP.HAS_SCROLL_WHEEL
    state = CarState(cp, cp_sp)
    parsers = state.get_can_parsers(cp, cp_sp)
    packer = CANPacker("tesla_model3_vehicle")
    sd = mocker.MagicMock(CP=cp, CP_SP=cp_sp, events=Events(), events_sp=EventsSP(), enabled=False, initialized=True)
    sd.params.get_bool.side_effect = lambda key: key == "Mads"
    sd.params.get.return_value = MadsScreenButtonType.OFF
    mocker.patch("openpilot.sunnypilot.mads.mads.Params", return_value=sd.params)
    mads = ModularAssistiveDrivingSystem(sd)

    def scroll(ticks, index=1):
      values = {"VCLEFT_switchStatusIndex": index, "VCLEFT_swcRightScrollTicks": ticks}
      return packer.make_can_msg("VCLEFT_switchStatus", CANBUS.vehicle, values)

    def step(*frames, gas=True, brake=False, override=False):
      parsers[Bus.adas].update([(0, frames)])
      cs, _ = state.update(parsers)
      cs.gasPressed, cs.brakePressed, cs.steeringDisengage = gas, brake, override
      sd.events.clear()
      sd.events_sp.clear()
      mads.update(cs)
      sd.CS_prev = cs
      return mads.active

    assert not step(scroll(-1), gas=False)
    assert not step()
    assert not step(scroll(-1))
    assert not step(scroll(1))
    assert not step(scroll(-1, index=0))
    assert not step(scroll(-1), brake=True)
    assert not step(scroll(0))
    assert not step(scroll(-1), override=True)
    assert not step(scroll(0))
    assert step(scroll(-1), scroll(0, index=0))
    assert step(scroll(0))
    assert step(scroll(-1))
    assert not sd.enabled
