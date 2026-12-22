from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, CAR
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, TeslaSafetyFlagsSP
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP


class TestTeslaScroll(OpenpilotTestCase):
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
