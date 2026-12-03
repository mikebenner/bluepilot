"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from functools import cache

import numpy as np

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
CURVE_SOURCES = (LongitudinalPlanSource.sccVision, LongitudinalPlanSource.sccMap)


def get_minimum_set_speed(is_metric: bool) -> int:
  return 30 if is_metric else 20


def icbm_with_op_long(CP) -> bool:
  """BluePilot: brands where ICBM may also run under openpilot longitudinal.

  On Ford the PCM keeps its own cruise setpoint under openpilot longitudinal and holds the car to
  it, and it still takes Set+/Set- presses. Letting ICBM manage that setpoint there gives the same
  set-speed behavior as ICBM on stock ACC: openpilot keeps the driver's set speed, Speed Limit
  Assist sets it to the limit directly, and the cluster is walked to match. Without it, Speed
  Limit Assist needs the cluster parked at 70/80 mph (120/130 km/h) as a ceiling.
  """
  return CP.brand == "ford"


@cache
def icbm_manages_set_speed_with_op_long(brand: str, op_long: bool) -> bool:
  """True when ICBM is on under openpilot longitudinal (CP_SP.pcmCruiseSpeed is False there).

  For callers that only have CarParams. The ICBM toggle is offroad-only, so one read per process is enough.
  """
  return op_long and brand == "ford" and Params().get_bool("IntelligentCruiseButtonManagement")


def set_speed_target(CS, LP_SP) -> float:
  """BluePilot: the speed (m/s) the PCM's set speed is walked to under openpilot longitudinal.

  The PCM's set speed is only a ceiling there: openpilot slows for a curve through its own acceleration command.
  Walking the cluster down to a Smart Cruise Control curve target and back up adds nothing to that, and near its
  set speed a Ford's PCM delivers only part of the acceleration openpilot asks for on the way out of the curve.
  So while a curve target leads the plan, the cluster stays at openpilot's set speed, or Speed Limit Assist's
  target when that is lower. Any other plan target is used as it is.

  The set speed is taken through the same 32-bit float the plan's own target is sent as: a set speed that falls on
  a half (54.5 km/h) otherwise rounds to a different cluster value in a curve than on the straight before it.
  """
  if LP_SP.longitudinalPlanSource not in CURVE_SOURCES:
    return LP_SP.vTarget
  target = float(np.float32(CS.vCruise * CV.KPH_TO_MS))
  assist = LP_SP.speedLimit.assist
  if assist.active and assist.vTarget > 0:
    target = min(target, assist.vTarget)
  return target
