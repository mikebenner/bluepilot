"""BluePilot MICI: Vehicle settings panel — cluster UI, lane changes on the cluster, Ford Radar Leads, car GPS,
12V battery limit, Report Firmware Status (Fords only)."""

import threading
from collections.abc import Callable

from openpilot.bluepilot.system.car_gps_bp import car_gps_supported
from openpilot.bluepilot.system.fw_status import truck_guard as fw_status_truck_guard
from openpilot.common.params import Params
from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigParamControlBP
from openpilot.selfdrive.ui.bp.mici.widgets.floatbutton import BigParamFloatControl
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog, SettingDescriptionDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller

FW_REPORT_ICON = "icons_mici/settings/device/info.png"
# What a report holds, the comma 3X button's confirmation text; here it opens on a long press, as setting descriptions do.
FW_REPORT_DETAILS = ("Sends this car's steering module part numbers, the other modules' software numbers, the fingerprint, " +
                     "the first 12 characters of the VIN (not the serial number) and this device's dongle ID to the " +
                     "BluePilot developers, to check them against BluePilot's firmware tuning tables. The car must have " +
                     "been on since the device started.")
FW_REPORT_HINT = "hold to see what's sent"


class VehicleLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable[[], None] | None = None):
    super().__init__()
    if back_callback is not None:
      self.set_back_callback(back_callback)
    self._params = Params()

    self.show_hands_free_ui = BigParamControlBP("Show BlueCruise UI on Cluster", "send_hands_free_cluster_msg")
    self.lane_change_cluster = BigParamControlBP("Show Lane Changes on Cluster", "BPLaneChangeCluster")
    self.lane_change_cluster.set_enabled(lambda: self.show_hands_free_ui._checked)  # needs the BlueCruise UI
    # Init-time param (read once at car init, mirrored into panda safety); takes effect after restart.
    # FORD_EDGE_MK2's pinion sensor only reports a relative angle -- the safety/control
    # layers already no-op this toggle there, so grey it out too (see values_ext.py
    # FORD_PINION_GEOMETRY_INDEX).
    self.steer_angle_curvature = BigParamControlBP("Use Pinion Yaw Sensor", "FordPrefSteerAngleCurvature")
    self.steer_angle_curvature.set_enabled(self._pinion_yaw_sensor_supported)
    # Ford Radar Leads: the CAN FD front radar's own leads (opendbc radar_canfd.py). Read at car start: changed offroad
    # only; grayed with a note on a car that can't use it
    self.canfd_radar_leads = BigParamControlBP("Ford Radar Leads", "FordPrefCanFdRadarLeads")
    self._radar_supported = True
    self.canfd_radar_leads.set_enabled(lambda: self._radar_supported and ui_state.is_offroad())
    # Read every few seconds by ubloxd/qcomgpsd, so it applies without a restart
    self.car_gps = BigParamControlBP("Use Car GPS", "BPCarGps")
    self.car_gps.set_enabled(lambda: car_gps_supported(ui_state.CP))
    self.vbatt_pause_charging = BigParamFloatControl("12V Battery Limit", "vbatt_pause_charging", min=11.0, max=14.0, step=0.1)

    # Report Firmware Status: the steering module's part numbers to the BluePilot developers (fw_status/report.py), the
    # comma 4 twin of the comma 3X button. Fords only; the send runs on its own thread and its outcome opens a dialog.
    self._fw_report_thread: threading.Thread | None = None
    self._fw_report_result: tuple[bool, str] | None = None
    self.fw_report_btn = BigButtonBP(tr("Report Firmware Status"), tr(FW_REPORT_HINT))
    self.fw_report_btn.set_click_callback(self._report_fw_status)
    self.fw_report_btn.set_long_press_callback(
      lambda: gui_app.push_widget(SettingDescriptionDialog(tr("Report Firmware Status"), tr(FW_REPORT_DETAILS))))
    self.fw_report_btn.set_enabled(lambda: self._fw_report_thread is None)
    self.fw_report_btn.set_visible(self._is_ford)

    self._scroller.add_widgets([
      self.show_hands_free_ui,
      self.lane_change_cluster,
      self.steer_angle_curvature,
      self.canfd_radar_leads,
      self.car_gps,
      self.vbatt_pause_charging,
      self.fw_report_btn,
    ])

    self._refresh_toggles = (
      ("send_hands_free_cluster_msg", self.show_hands_free_ui),
      ("BPLaneChangeCluster", self.lane_change_cluster),
      ("FordPrefSteerAngleCurvature", self.steer_angle_curvature),
      ("FordPrefCanFdRadarLeads", self.canfd_radar_leads),
      ("BPCarGps", self.car_gps),
    )

    ui_state.add_offroad_transition_callback(self._update_toggles)

  @staticmethod
  def _pinion_yaw_sensor_supported() -> bool:
    return ui_state.CP is None or ui_state.CP.carFingerprint != "FORD_EDGE_MK2"

  @staticmethod
  def _canfd_radar_supported() -> bool:
    """Ford Radar Leads can read the front radar: a CAN FD Ford (the car code also checks for the radar on bus 1 at car
    start). Truck: upstream has this in lib/vehicle_support.py, which this base doesn't have."""
    CP = ui_state.CP
    if CP is None:
      return True
    try:
      from opendbc.car.ford.values import FordFlags
    except ImportError:
      return True
    return str(CP.brand) == "ford" and bool(CP.flags & FordFlags.CANFD)

  @staticmethod
  def _is_ford() -> bool:
    return ui_state.CP is not None and str(ui_state.CP.brand) == "ford"

  def show_event(self):
    super().show_event()
    self._update_toggles()
    if self._fw_report_thread is None:  # back to what it sends, after a past send's "sent" / "not sent"
      self.fw_report_btn.set_value(tr(FW_REPORT_HINT))

  def _update_toggles(self):
    ui_state.update_params()
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    self._radar_supported = self._canfd_radar_supported()
    if not self._radar_supported:
      self.canfd_radar_leads.set_value(tr("not supported on this vehicle"))
    else:
      self.canfd_radar_leads.set_value("" if ui_state.is_offroad() else "Offroad only")

  def _report_fw_status(self):
    """Confirm, then send on a thread; _update_state opens the outcome's dialog."""
    if self._fw_report_thread is not None:
      return

    def run():
      # Truck: through the truck's guard, which sends nothing when one of the steering module's part numbers is missing
      self._fw_report_result = fw_status_truck_guard.report_now()

    def start():
      if self._fw_report_thread is None:
        self._fw_report_result = None
        self.fw_report_btn.set_value(tr("sending..."))
        self._fw_report_thread = threading.Thread(target=run, name="bp_fw_status_report", daemon=True)
        self._fw_report_thread.start()

    # What's sent opens on a long press (FW_REPORT_DETAILS); the slider only has room for a short phrase.
    gui_app.push_widget(BigConfirmationDialog(f"{tr('slide to send')}\n{tr('firmware status')}",
                                              gui_app.texture(FW_REPORT_ICON, 64, 64), confirm_callback=start))

  def _check_fw_report_done(self):
    """On the UI thread: when the send has finished, show what happened."""
    thread = self._fw_report_thread
    if thread is None or thread.is_alive():
      return
    self._fw_report_thread = None
    ok, message = self._fw_report_result or (False, "Not sent: the report stopped unexpectedly.")
    # Truck: "not confirmed" over the guard's text for a report that may have arrived, where upstream has "not sent"
    failed = tr(fw_status_truck_guard.heading(message))
    self.fw_report_btn.set_value(tr("sent") if ok else failed)
    if ok:
      gui_app.push_widget(BigDialog(tr("sent"), tr("thank you!")))
    else:
      gui_app.push_widget(SettingDescriptionDialog(failed, message))

  def _update_state(self):
    super()._update_state()
    self._check_fw_report_done()
