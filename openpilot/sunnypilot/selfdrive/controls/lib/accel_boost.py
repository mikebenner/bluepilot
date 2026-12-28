"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD

ACCEL_BOOST_MIN_SPEED = 1.0
ACCEL_BOOST_MAX = (0.4, 0.25, 0.1)  # aggressive, standard, relaxed, m/s^2
ACCEL_BOOST_BUILD, ACCEL_BOOST_RELEASE = 0.2, 1.0  # m/s^3
BRAKE_PROB = (0.1, 0.3)  # the model's brake press in 4 s: it wants to slow
GAS_PROB = (0.6, 0.8)  # predicts a human gas press at this hypothesis at about 23%
CURVE_LAT_ACCEL = (1.5, 2.5)
MODEL_SLOWS = -0.05  # m/s^2: the model's own request, smoothed, below this is a request to slow: no boost
MODEL_SLOWS_CLEAR = -0.02  # m/s^2: and the boost may build again only once the smoothed request is back above this
MODEL_BEND = 0.8  # m/s^2: the model's own predicted lateral accel within MODEL_BEND_T ahead at or above this: no boost
MODEL_BEND_CLEAR = 0.6  # m/s^2: and the boost may build again only once it has stayed below this for MODEL_BEND_HOLD
MODEL_BEND_T = 6.0  # s
MODEL_BEND_HOLD = 2.0  # s


def get_bend_lat_accel(model, horizon=None):
  """The largest lateral accel in the model's plan within horizon s (MODEL_BEND_T by default): its yaw rate times its
  own planned speed, as Smart Cruise Control vision computes it (vision takes the 97th percentile over the whole plan).
  inf when the plan is missing, its arrays differ in length, any value is not a number, or its times do not reach the
  horizon, so the boost stands aside rather than guess."""
  horizon = MODEL_BEND_T if horizon is None else horizon
  t = np.array(model.orientationRate.t, dtype=float)
  yaw_rate = np.array(model.orientationRate.z, dtype=float)
  speed = np.array(model.velocity.x, dtype=float)
  if not len(t) or len(t) != len(yaw_rate) or len(t) != len(speed):
    return math.inf
  if not (np.isfinite(t).all() and np.isfinite(yaw_rate).all() and np.isfinite(speed).all()) or t[-1] < horizon:
    return math.inf
  return float(np.abs(yaw_rate * speed)[t <= horizon].max())


def get_boost_max(personality=log.LongitudinalPersonality.standard):
  if personality == log.LongitudinalPersonality.relaxed:
    return ACCEL_BOOST_MAX[2]
  elif personality == log.LongitudinalPersonality.standard:
    return ACCEL_BOOST_MAX[1]
  # YOLO and Texas, BluePilot's closer gaps, take aggressive's, as openpilot's own boost does (accel_boost.py there)
  elif personality in (log.LongitudinalPersonality.aggressive, log.LongitudinalPersonality.yolo, log.LongitudinalPersonality.texas):
    return ACCEL_BOOST_MAX[0]
  else:
    raise NotImplementedError("Longitudinal personality not supported")


class AccelBoostSP:
  def __init__(self):
    self.params = Params()
    self.frame = -1
    self.enabled = False
    self.boost = 0.0
    self.total_boost = 0.0
    # a frame or two just under MODEL_SLOWS does not close the gate. A single deep frame still can: about -0.36 from a
    # request near zero, about -0.95 from +0.1. The model's request (itself smooth) showed no such frame on the drives
    # since 2026-12-04.
    self.request_filter = FirstOrderFilter(0.0, 0.3, DT_MDL, initialized=False)
    self.model_slows = False
    self.model_bend = False
    self.model_bend_hold = 0

  def update_params(self):
    self.frame += 1
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) != 0:
      return False
    enabled = self.params.get_bool("AccelBoostSP")
    if enabled == self.enabled:
      return False
    self.enabled = enabled
    self.reset()
    return True

  def reset(self):
    self.boost = self.total_boost = 0.0
    self.request_filter.initialized = False
    self.model_slows = False
    # Truck: the bend gate's hold starts again, so a reset inside a bend (a missed frame, a moment disengaged) does not
    # let the boost back in while the plan still shows the bend between the two lines
    self.model_bend, self.model_bend_hold = True, round(MODEL_BEND_HOLD / DT_MDL)

  def update_model_bend(self, model):
    # Truck: a bend in the model's plan closes the gate; it opens again once the plan has stayed under
    # MODEL_BEND_CLEAR for MODEL_BEND_HOLD (a frame back between the two lines starts the hold again)
    lat = get_bend_lat_accel(model)
    if lat >= MODEL_BEND:
      self.model_bend = True
      self.model_bend_hold = round(MODEL_BEND_HOLD / DT_MDL)
    elif self.model_bend and lat < MODEL_BEND_CLEAR:
      self.model_bend_hold -= 1
      self.model_bend = self.model_bend_hold > 0
    elif self.model_bend:
      self.model_bend_hold = round(MODEL_BEND_HOLD / DT_MDL)

  def update(self, sm, output_a_target_e2e, curve_offset):
    model = sm['modelV2']
    brake_probs = model.meta.disengagePredictions.brakePressProbs
    gas_probs = model.meta.disengagePredictions.gasPressProbs
    # Truck: no boost while upstream's curve slowdown is in the target (curve_offset), as upstream's own boost does.
    # A boost that had built up goes at once, so it cannot turn that slowdown into acceleration.
    # Truck: a request, a press probability or a curvature that is not a number resets too, so none can stick in the
    # smoothing below or come out as the boost
    if not sm['selfdriveState'].enabled or len(brake_probs) < 2 or len(gas_probs) < 2 or curve_offset != 0.0 or \
       not all(math.isfinite(x) for x in (output_a_target_e2e, brake_probs[1], gas_probs[1], model.action.desiredCurvature)):
      self.reset()  # Truck: which also starts the bend gate's hold (upstream's curve slowdown is a bend too)
      return output_a_target_e2e
    # Truck: no boost while the model itself asks to slow, however gently (a bend ahead, mostly). curve_offset above is
    # always 0 with Smart Cruise Control vision on, so without this the boost turned the model's gentle easing before a
    # bend into holding or gaining speed. The boost goes at its release rate and builds again once the request clears.
    self.request_filter.update(output_a_target_e2e)
    self.model_slows = self.request_filter.x < (MODEL_SLOWS_CLEAR if self.model_slows else MODEL_SLOWS)

    want = max(float(np.interp(brake_probs[1], BRAKE_PROB, [1.0, 0.0])), float(np.interp(gas_probs[1], GAS_PROB, [0.0, 1.0])))
    # Truck: and none in a bend or with one in the model's plan (drive b8: the boost came back inside one bend while the
    # model asked +0.01 to +0.12 and added 46 -> 49 mph before the next). A predicted gas press does not reopen it.
    self.update_model_bend(model)
    want = 0.0 if model.action.shouldStop or self.model_slows or self.model_bend else want
    want *= float(np.interp(abs(model.action.desiredCurvature) * sm['carState'].vEgo ** 2, CURVE_LAT_ACCEL, [1.0, 0.0]))
    target = want * get_boost_max(sm['selfdriveState'].personality)
    self.boost = float(np.clip(target, self.boost - ACCEL_BOOST_RELEASE * DT_MDL, self.boost + ACCEL_BOOST_BUILD * DT_MDL))
    speed_scale = np.interp(sm['carState'].vEgo, [ACCEL_BOOST_MIN_SPEED, 2 * ACCEL_BOOST_MIN_SPEED], [0.0, 1.0])
    self.total_boost = self.boost * speed_scale * np.interp(output_a_target_e2e, [-0.7, -0.2, 5.0], [0.0, 1.0, 1.0], right=0.0)
    return output_a_target_e2e + self.total_boost
