"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD, get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE, LIMIT_ADAPT_ACC
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy, OffsetType

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source

ALL_SOURCES = tuple(SpeedLimitSource.schema.enumerants.values())

# Truck: with the map first and the camera second, the camera's limit took over whenever the map gave none (a way with
# no limit in the map data, or the step from one way to the next), and the map usually came back the same: 72 -> 61 at
# 70 mph and back, for a 55 the camera had read miles earlier. See SpeedLimitResolver._hold_map_limit.
MAP_LIMIT_HOLD_MIN_STOOD = 100.  # m the map must have given its limit for it to be carried into a stretch where the map gives none
MAP_LIMIT_HOLD_CAMERA_OLD = 200.  # m the map must have been preferred over the camera's limit for that limit to be old news
MAP_LIMIT_HOLD_MAX_CAMERA_BELOW = 4.5  # m/s (10 mph): an old camera limit further below the map's than this is used all the same
MAP_LIMIT_HOLD_MAX_STEP = 1.  # s between two updates beyond which both of those distances are counted from zero again

# A lower map limit that mapd itself says ends within this distance, with the limit from before it (or a higher one)
# back after it, is a stretch of map data too short to be a posted change: a way mistagged (50 for 50 mph read as
# 50 km/h) or a short connector way. The limit from before it stays until that stretch ends, for at most 1.5 x this
# driven. The camera reading a new limit ends it at once.
# mapd gives the distance to the limit ahead in a straight line, so on a winding road the stretch can be longer along
# the road than this; the 1.5 x cap on distance driven and a camera reading still end it.
MAP_ISLAND_MAX_LENGTH = 200.  # m (Mike, 2026-12-12; the longest seen was announced 133 m long)
MAP_ISLAND_AHEAD_TOLERANCE = CV.KPH_TO_MS  # m/s: a limit ahead this much under the one before still counts as it

# Truck, map first: a sign the camera read after the map's limit took its value, and lower than it, is the newer posted
# limit (c8: a permanent 30 read while the map still gave 40 for 853 m engaged). Only where the map's limit is 55 mph
# or less: on freeways the camera reads the white TRUCKS 55 plates as the limit, and it flags none of them (no
# restriction or second-sign field set on any of 53 such 55s over 95 drives). And not a reading under 20 mph (it reads 5 now
# and then). Mike, 2026-12-15. See SpeedLimitResolver._camera_lower_newer.
CAMERA_LOWER_MAX_MAP = 55 * CV.MPH_TO_MS  # m/s: the highest map limit a newer, lower camera reading may replace
CAMERA_LOWER_MIN = 20 * CV.MPH_TO_MS  # m/s: a camera reading under this is no reading for the rule
CAMERA_LOWER_TOLERANCE = CV.KPH_TO_MS  # m/s: a reading must be this much under the map's limit (a sign in other units)
CAMERA_LOWER_SAME_ROAD = 300.  # m: a map limit that changes and comes back within this, or a gap in the map no longer
                               # than this, is the same road (a flicker, a short gap); beyond it the map's limit is a new one


class SpeedLimitResolver:
  limit_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  distance_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  v_ego: float
  speed_limit: float
  speed_limit_last: float
  speed_limit_final: float
  speed_limit_final_last: float
  distance: float
  source: custom.LongitudinalPlanSP.SpeedLimit.Source
  speed_limit_offset: float

  def __init__(self):
    self.params = Params()
    self.frame = -1

    self._gps_location_service = get_gps_location_service(self.params)
    self.limit_solutions = {}  # Store for speed limit solutions from different sources
    self.distance_solutions = {}  # Store for distance to current speed limit start for different sources

    self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
    self.policy = get_sanitize_int_param(
      "SpeedLimitPolicy",
      Policy.min().value,
      Policy.max().value,
      self.params
    )
    self._policy_to_sources_map = {
      Policy.car_state_only: [SpeedLimitSource.car],
      Policy.map_data_only: [SpeedLimitSource.map],
      Policy.car_state_priority: [SpeedLimitSource.car, SpeedLimitSource.map],
      Policy.map_data_priority: [SpeedLimitSource.map, SpeedLimitSource.car],
      Policy.combined: [SpeedLimitSource.car, SpeedLimitSource.map],
    }
    self.source = SpeedLimitSource.none
    for source in ALL_SOURCES:
      self._reset_limit_sources(source)

    self.is_metric = self.params.get_bool("IsMetric")
    self.offset_type = get_sanitize_int_param(
      "SpeedLimitOffsetType",
      OffsetType.min().value,
      OffsetType.max().value,
      self.params
    )
    self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

    self.speed_limit = 0.
    self.speed_limit_last = 0.
    self.speed_limit_final = 0.
    self.speed_limit_final_last = 0.
    self.speed_limit_offset = 0.

    # Truck: the map limit carried into a gap (see _hold_map_limit)
    self.v_ego = 0.
    self._hold_update_t: float | None = None  # s, the model frame time of the last update
    self._reset_map_limit_hold()

    # a lower map limit on a stretch too short to be a posted change (see _map_island)
    self._island: tuple[float, float, float] | None = None  # (the map's limit on it, the limit kept, the camera's then)
    self._island_driven = 0.  # m
    self._island_update_t: float | None = None  # s, the model frame time of the last update, for the distance driven

    # a newer, lower camera reading under map first (see _camera_lower_newer)
    self._reset_camera_lower()

  def _reset_camera_lower(self) -> None:
    self._cl_raw_map = 0.  # m/s, the map's current limit as mapd gives it on this update: no hold, island or limit ahead
    self._cl_ahead = (0., 0.)  # (m/s, m) the map's limit ahead and its distance on this update
    self._cl_step = 0.  # m driven since the last update, from the model frames' own times
    self._cl_map = 0.  # m/s, the map's limit as last given (a gap does not clear it)
    self._cl_camera = 0.  # m/s, the camera's limit on the last update
    self._cl_reading = 0.  # m/s, the camera's last reading since the map's limit took its value; 0 if none
    self._cl_left: list[float] | None = None  # [the map's limit, the reading, m driven] since the map left a limit with a reading
    self._cl_gap = 0.  # m driven with no limit from the map that the hold does not carry
    self._cl_short = 0.  # m driven on a short map stretch inside the rule (see below)

  def _reset_map_limit_hold(self) -> None:
    self._hold_limit = 0.  # m/s, the map's last limit
    self._hold_limit_stood = 0.  # m driven with the map giving it
    self._holding: bool | None = None  # in a gap: is the limit carried; None while the map gives one
    self._hold_car_limit = 0.  # m/s, the camera's limit on the last update
    self._hold_car_overridden = 0.  # m driven with the map giving its limit since the camera's limit last changed

  def update_speed_limit_states(self) -> None:
    self.speed_limit_final = self.speed_limit + self.speed_limit_offset

    if self.speed_limit > 0.:
      self.speed_limit_last = self.speed_limit
      self.speed_limit_final_last = self.speed_limit_final

  @property
  def speed_limit_valid(self) -> bool:
    return self.speed_limit > 0.

  @property
  def speed_limit_last_valid(self) -> bool:
    return self.speed_limit_last > 0.

  def update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
      self.is_metric = self.params.get_bool("IsMetric")
      self.offset_type = self.params.get("SpeedLimitOffsetType", return_default=True)
      self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

  def _get_speed_limit_offset(self) -> float:
    if self.offset_type == OffsetType.off:
      return 0
    elif self.offset_type == OffsetType.fixed:
      return float(self.offset_value * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS))
    elif self.offset_type == OffsetType.percentage:
      return float(self.offset_value * 0.01 * self.speed_limit)
    else:
      raise NotImplementedError("Offset not supported")

  def _reset_limit_sources(self, source: custom.LongitudinalPlanSP.SpeedLimit.Source) -> None:
    self.limit_solutions[source] = 0.
    self.distance_solutions[source] = 0.

  def _get_from_car_state(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.car)
    self.limit_solutions[SpeedLimitSource.car] = sm['carStateSP'].speedLimit
    self.distance_solutions[SpeedLimitSource.car] = 0.

  def _get_from_map_data(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.map)
    self._process_map_data(sm)

  def _hold_map_limit(self, sm: messaging.SubMaster) -> None:
    """Truck, map first only: where the map stops giving a limit, its last one stays the map's solution until a source
    gives a limit again, on three conditions. The map had given that limit for MAP_LIMIT_HOLD_MIN_STOOD, so a value
    that only flickered up is not carried. The camera has nothing to set against it: no limit, or one the map had
    already been preferred over for MAP_LIMIT_HOLD_CAMERA_OLD and that is no more than MAP_LIMIT_HOLD_MAX_CAMERA_BELOW
    under the map's. A limit the camera read closer to the gap than that may be the sign for the road ahead, and one
    far below the map's is what an exit ramp looks like while the map still follows the road just left: in both cases
    the camera's limit is used at once, as without the hold. And the camera reads nothing on the way: any limit it
    newly shows ends the hold for the rest of the gap. The camera going blank is not a reading. Runs after both
    sources are read; every other policy is left as it was.

    Nothing else ends the hold: no distance and no time. An end that no sign and no map data stand behind is a limit
    change made up here, and Speed Limit Assist acts on a change: it put the limit back over a set speed the driver
    had lowered by hand (review 14, rounds 2 and 3). Without the hold the last limit already stays for as long as it
    takes when the camera shows none; this is the same for a camera limit that was old news when the gap began, which
    does not get newer on the way. A gap the camera ended, or one not carried at all, starts both counts again when
    the map comes back."""
    step = self._hold_step(sm)
    if Policy(self.policy) != Policy.map_data_priority:
      self._reset_map_limit_hold()
      return
    if step is None:  # a break in the frames: what had stood is counted from here; a limit being carried stays
      self._hold_limit_stood = self._hold_car_overridden = step = 0.

    car_limit = self.limit_solutions[SpeedLimitSource.car]
    map_limit = self.limit_solutions[SpeedLimitSource.map]
    camera_changed = car_limit != self._hold_car_limit  # any other number is a reading: 40 km/h is not 25 mph
    if camera_changed:
      self._hold_car_limit, self._hold_car_overridden = car_limit, 0.

    if map_limit > 0.:
      if self.distance_solutions[SpeedLimitSource.map] > 0.:  # a limit ahead applied early: not one to carry
        self._reset_map_limit_hold()
        return
      # a number first seen on this update has stood 0 m: the way here was driven with the one before it. Both counts
      # also start again when the map comes back from a gap that was not carried to its end
      back = self._holding is False
      self._hold_limit_stood = 0. if back or map_limit != self._hold_limit else self._hold_limit_stood + step
      self._hold_car_overridden = 0. if back or camera_changed else self._hold_car_overridden + step
      self._hold_limit, self._holding = map_limit, None  # the number carried is the map's last one, exactly
      return

    if self._hold_limit <= 0.:
      return
    if self._holding is None:  # the gap begins
      camera_is_old_news = (self._hold_car_overridden >= MAP_LIMIT_HOLD_CAMERA_OLD and
                            self._hold_limit - car_limit <= MAP_LIMIT_HOLD_MAX_CAMERA_BELOW)
      self._holding = self._hold_limit_stood >= MAP_LIMIT_HOLD_MIN_STOOD and (car_limit <= 0. or camera_is_old_news)
    elif camera_changed and car_limit > 0.:
      self._holding = False

    if self._holding:
      self.limit_solutions[SpeedLimitSource.map] = self._hold_limit

  def _hold_step(self, sm: messaging.SubMaster) -> float | None:
    """m driven since the last update, by the model frames' own times: the planner runs once per frame it receives,
    and a frame it missed was driven all the same. None after a break longer than MAP_LIMIT_HOLD_MAX_STEP."""
    try:
      t = float(sm.logMonoTime['modelV2']) * 1e-9
    except (AttributeError, KeyError, TypeError, ValueError):
      t = None  # no frame time (a test's messages): one model frame per update
    dt = DT_MDL if t is None or self._hold_update_t is None else max(t - self._hold_update_t, 0.)
    self._hold_update_t = t if t is None or self._hold_update_t is None else max(t, self._hold_update_t)
    return None if dt > MAP_LIMIT_HOLD_MAX_STEP else (self.v_ego if self.v_ego > 0. else 0.) * dt

  def _process_map_data(self, sm: messaging.SubMaster) -> None:
    gps_data = sm[self._gps_location_service]
    map_data = sm['liveMapDataSP']

    gps_fix_age = time.monotonic() - gps_data.unixTimestampMillis * 1e-3
    if gps_fix_age > LIMIT_MAX_MAP_DATA_AGE:
      self._cl_raw_map, self._cl_ahead = 0., (0., 0.)  # Truck: no limit from the map on this update
      self._map_island(sm, 0., 0., 0.)  # Truck: no limit from the map on this update, for the island's bookkeeping
      return

    speed_limit = map_data.speedLimit if map_data.speedLimitValid else 0.
    next_speed_limit = map_data.speedLimitAhead if map_data.speedLimitAheadValid else 0.

    self._calculate_map_data_limits(sm, speed_limit, next_speed_limit)

  def _calculate_map_data_limits(self, sm: messaging.SubMaster, speed_limit: float, next_speed_limit: float) -> None:
    gps_data = sm[self._gps_location_service]
    map_data = sm['liveMapDataSP']

    distance_since_fix = self.v_ego * (time.monotonic() - gps_data.unixTimestampMillis * 1e-3)
    distance_to_speed_limit_ahead = max(0., map_data.speedLimitAheadDistance - distance_since_fix)

    self._cl_raw_map, self._cl_ahead = speed_limit, (next_speed_limit, map_data.speedLimitAheadDistance)  # Truck
    speed_limit = self._map_island(sm, speed_limit, next_speed_limit, map_data.speedLimitAheadDistance)
    self.limit_solutions[SpeedLimitSource.map] = speed_limit
    self.distance_solutions[SpeedLimitSource.map] = 0.

    # FIXME-SP: this is not working as expected
    if 0. < next_speed_limit < self.v_ego:
      adapt_time = (next_speed_limit - self.v_ego) / LIMIT_ADAPT_ACC
      adapt_distance = self.v_ego * adapt_time + 0.5 * LIMIT_ADAPT_ACC * adapt_time ** 2

      if distance_to_speed_limit_ahead <= adapt_distance:
        self.limit_solutions[SpeedLimitSource.map] = next_speed_limit
        self.distance_solutions[SpeedLimitSource.map] = distance_to_speed_limit_ahead

  def _island_step(self, sm: messaging.SubMaster) -> float:
    """m driven since the last update, by the model frames' own times (a frame the planner missed was driven all the
    same), as the map-limit hold counts it; one model frame when the messages carry no frame times."""
    try:
      t = float(sm.logMonoTime['modelV2']) * 1e-9
    except (AttributeError, KeyError, TypeError, ValueError):
      t = None
    dt = DT_MDL if t is None or self._island_update_t is None else max(t - self._island_update_t, 0.)  # all of it
    if t is not None:
      self._island_update_t = t if self._island_update_t is None else max(t, self._island_update_t)
    return max(self.v_ego, 0.) * dt

  def _map_island(self, sm: messaging.SubMaster, speed_limit: float, next_speed_limit: float, next_distance: float) -> float:
    """The map's current limit, or the limit in force before it while the map gives a lower one on a stretch it says is
    short.

    A, the limit in force, is what the resolver gave on its last update, whatever the source. A stretch starts where the
    map gives B under A on a message that also gives a limit ahead at or above A within MAP_ISLAND_MAX_LENGTH, and the
    camera does not read a limit under A (both less MAP_ISLAND_AHEAD_TOLERANCE, for a sign or a way in the other
    units). While the map keeps giving B, A stays the map's limit. The stretch ends when the map gives another limit
    than B, the camera reads a limit under A, A stops being in force (or something higher), or the car has driven
    1.5 x MAP_ISLAND_MAX_LENGTH on it, counted across gaps in the map data and across one stretch following another.
    Through a gap the map-limit hold carries what it carries, A here; the cap is applied when the map gives B again, a
    fresh reading: changing the limit in the gap itself would look to Speed Limit Assist like a new posted limit and
    undo a set speed the driver lowered (review round 2)."""
    car_limit = self.limit_solutions[SpeedLimitSource.car]
    in_force = self.speed_limit  # resolved on the last update
    step = self._cl_step = self._island_step(sm)

    driven_before = 0.  # m already driven on a stretch that ends here, for one that starts right after it
    if self._island is not None:
      low, keep, camera = self._island
      self._island_driven += step
      reading_under = 0. < car_limit < keep - MAP_ISLAND_AHEAD_TOLERANCE and car_limit != camera
      over = self._island_driven > 1.5 * MAP_ISLAND_MAX_LENGTH
      kept = in_force >= keep - MAP_ISLAND_AHEAD_TOLERANCE
      if speed_limit <= 0.:  # a gap: the hold (map-first) carries the map's last solution, here A
        if reading_under or not kept:
          self._island = None
        return speed_limit
      if speed_limit == low and not (over or reading_under or not kept):
        return keep
      self._island, driven_before = None, self._island_driven
      if speed_limit == low:  # longer than the map said, a sign read on it, or A no longer in force: a real limit
        return speed_limit

    if speed_limit <= 0.:
      return speed_limit
    before = in_force
    camera_below = 0. < car_limit < before - MAP_ISLAND_AHEAD_TOLERANCE
    if (0. < speed_limit < before and next_speed_limit >= before - MAP_ISLAND_AHEAD_TOLERANCE and
        0. < next_distance <= MAP_ISLAND_MAX_LENGTH and not camera_below and driven_before < 1.5 * MAP_ISLAND_MAX_LENGTH):
      self._island, self._island_driven = (speed_limit, before, car_limit), driven_before
      return before
    return speed_limit

  def _camera_lower_newer(self) -> bool:
    """Truck, map first only: whether the camera's last reading is the limit instead of the map's. It is when the camera
    read it after the map's limit took its value (a later update, not the same one), it is at least CAMERA_LOWER_MIN
    and more than CAMERA_LOWER_TOLERANCE under the map's limit, and the map's limit is CAMERA_LOWER_MAX_MAP or less.
    The camera's reading is then the car's solution, and it stays so when the camera goes blank.

    It ends only on a reading: the map giving another limit (newer than the camera's), or the camera reading another
    one (a reading under CAMERA_LOWER_MIN is no reading here). The camera going blank, a gap in the map data, and the
    map coming back with the limit it had are not readings: changing the limit there would look to Speed Limit Assist
    like a new posted limit and undo a set speed the driver chose (the map island guard's review round 2). Runs after
    the hold and the island guard, on the map's solution as map first would use it; every other policy is left as it
    was."""
    if Policy(self.policy) != Policy.map_data_priority:
      self._reset_camera_lower()
      return False
    car_limit = self.limit_solutions[SpeedLimitSource.car]
    raw_map = self._cl_raw_map
    floor = CAMERA_LOWER_MIN - 0.01  # the camera's 20 mph arrives as a float32 a hair under 20 mph in m/s
    # a reading is another number at the floor or over it: a blank or a lower misread in between is no reading, so the
    # same sign showing again after it is not a new one
    camera_read = car_limit >= floor and car_limit != self._cl_camera
    if car_limit >= floor:
      self._cl_camera = car_limit
    step = self._cl_step
    # a gap the hold does not carry; one it carries is the same road by the hold's own rules (the camera reading anything
    # new ends the hold), and ending the reading there would change the limit with nothing read: Speed Limit Assist
    # would take it as a new posted limit over the driver's own set speed (the island guard's review round 2)
    if self.limit_solutions[SpeedLimitSource.map] <= 0.:
      self._cl_gap += step
    if self._cl_left is not None:
      self._cl_left[2] += step
      if camera_read or self._cl_left[2] > CAMERA_LOWER_SAME_ROAD:
        self._cl_left = None
    # A dip the map gives between a reading in force and its own limit, with that limit announced again within
    # MAP_ISLAND_MAX_LENGTH, is a short stretch, as the island guard sees a short drop: not a new map limit (for up to
    # CAMERA_LOWER_SAME_ROAD). Only that: a rise, a drop to the reading or under it (the island guard's), or a sign read on
    # this update is the map's or the camera's as usual (review round 2).
    next_limit, next_distance = self._cl_ahead
    short = (self._cl_reading > 0. and self._cl_reading < raw_map < self._cl_map - CAMERA_LOWER_TOLERANCE and
             not camera_read and next_limit >= self._cl_map - CAMERA_LOWER_TOLERANCE and
             0. < next_distance <= MAP_ISLAND_MAX_LENGTH)
    self._cl_short = self._cl_short + step if short else 0.
    short = short and self._cl_short <= CAMERA_LOWER_SAME_ROAD
    # The map's new current limit is newer than any reading. Not the value the island guard keeps, a short stretch, nor
    # a limit ahead applied early (raw_map is the map's current limit, before all three). A limit the map gives for under
    # CAMERA_LOWER_SAME_ROAD and then leaves for the one it had is a flicker: the reading stands again (the first one, over
    # any number of such changes). After a gap longer than that, even the limit the map had is a new one (another road with
    # the same number). A sign read on the same update as the map's change ends any reading before it.
    gap = self._cl_gap > CAMERA_LOWER_SAME_ROAD
    if raw_map > 0. and self._island is None and not short and (raw_map != self._cl_map or gap):
      restored = 0.
      if camera_read or gap:
        self._cl_left = None
      elif self._cl_left is not None and raw_map == self._cl_left[0]:
        restored, self._cl_left = self._cl_left[1], None
      elif self._cl_left is None and self._cl_reading > 0.:
        self._cl_left = [self._cl_map, self._cl_reading, 0.]
      self._cl_reading, self._cl_map = restored, raw_map
    elif camera_read:
      self._cl_reading = car_limit
    if raw_map > 0.:
      self._cl_gap = 0.

    # against the map's current limit; the last one it gave while the hold carries it, in an island or a short stretch;
    # never one ahead. In a gap the hold does not carry the rule stands aside, as map first did without it
    if self.limit_solutions[SpeedLimitSource.map] <= 0.:
      map_limit = 0.
    else:
      map_limit = raw_map if raw_map > 0. and self._island is None and not short else self._cl_map
    wins = (0. < map_limit <= CAMERA_LOWER_MAX_MAP + 0.01 and floor <= self._cl_reading < map_limit - CAMERA_LOWER_TOLERANCE)
    if wins:
      self.limit_solutions[SpeedLimitSource.car] = self._cl_reading
      self.distance_solutions[SpeedLimitSource.car] = 0.
    return wins

  def _get_source_solution_according_to_policy(self) -> custom.LongitudinalPlanSP.SpeedLimit.Source:
    sources_for_policy = self._policy_to_sources_map[Policy(self.policy)]

    if Policy(self.policy) != Policy.combined:
      # They are ordered in the order of preference, so we pick the first that's non-zero
      for source in sources_for_policy:
        if self.limit_solutions[source] > 0.:
          return source
      return SpeedLimitSource.none

    sources_with_limits = [(s, limit) for s, limit in [(s, self.limit_solutions[s]) for s in sources_for_policy] if limit > 0.]
    if sources_with_limits:
      return min(sources_with_limits, key=lambda x: x[1])[0]

    return SpeedLimitSource.none

  def _resolve_limit_sources(self, sm: messaging.SubMaster) -> tuple[float, float, custom.LongitudinalPlanSP.SpeedLimit.Source]:
    """Get limit solutions from each data source"""
    self._get_from_car_state(sm)
    self._get_from_map_data(sm)
    self._hold_map_limit(sm)  # Truck

    if self._camera_lower_newer():  # Truck
      source = SpeedLimitSource.car
    else:
      source = self._get_source_solution_according_to_policy()
    speed_limit = self.limit_solutions[source] if source else 0.
    distance = self.distance_solutions[source] if source else 0.

    return speed_limit, distance, source

  def update(self, v_ego: float, sm: messaging.SubMaster) -> None:
    self.v_ego = v_ego
    self.update_params()

    self.speed_limit, self.distance, self.source = self._resolve_limit_sources(sm)
    self.speed_limit_offset = self._get_speed_limit_offset()

    self.update_speed_limit_states()

    self.frame += 1
