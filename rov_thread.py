"""
rov_thread.py  —  PySide6 QThread wrapper
Wraps Controller, PixhawkBridge, and JetsonGripperClient with ZERO
modifications to those files. All original scripts run exactly as written.

Strategy:
  - PixhawkBridge and JetsonGripperClient run in their own daemon threads
    (exactly as main.py did).
  - The QThread's run() loop polls PixhawkBridge's public/name-mangled
    state every tick and emits Qt signals only when something changes.
  - Controller.read() is called each tick; gain/gripper changes are
    detected by comparing to previous values.

Signals emitted (connect to your GUI / TTS layer):
  status_changed(str)       — human-readable string for TTS / status label
  armed_changed(bool)       — True = armed, False = disarmed
  mode_changed(str)         — "MANUAL" | "STABILIZE" | "ALT_HOLD"
  gain_changed(int)         — 10 | 25 | 50 | 75 | 100
  connected_changed(bool)   — Pixhawk link up / down
  gripper_changed(int, int) — (gripper_a, gripper_b)
  controller_changed(bool)  — True = joystick found, False = lost
  view_next()               — Y pressed: cycle camera view forward
  view_prev()               — X pressed: cycle camera view backward

Usage:
    from rov_thread import ROVThread

    self.rov = ROVThread()
    self.rov.status_changed.connect(self.on_status)       # → TTS / label
    self.rov.armed_changed.connect(self.on_armed)
    self.rov.mode_changed.connect(self.on_mode)
    self.rov.gain_changed.connect(self.on_gain)
    self.rov.connected_changed.connect(self.on_connected)
    self.rov.gripper_changed.connect(self.on_gripper)
    self.rov.controller_changed.connect(self.on_controller)
    self.rov.view_next.connect(self.on_view_next)
    self.rov.view_prev.connect(self.on_view_prev)
    self.rov.start()

    # on shutdown:
    self.rov.stop()
    self.rov.wait()
"""

import threading
import time

from PySide6.QtCore import QThread, Signal

# ── your original scripts, untouched ──────────────────────────────────────── #
from Control.controller     import Controller
from Control.pixhawk_bridge import PixhawkBridge
from Control.jetson_gripper import JetsonGripperClient

LOOP_HZ = 200


class ROVThread(QThread):

    # ── Signals ───────────────────────────────────────────────────────────── #
    status_changed    = Signal(str)       # any human-readable event → TTS
    armed_changed     = Signal(bool)
    mode_changed      = Signal(str)
    gain_changed      = Signal(int)
    connected_changed = Signal(bool)
    gripper_changed   = Signal(int, int)  # (gripper_a, gripper_b)
    controller_changed= Signal(bool)      # joystick present / lost
    view_next         = Signal()          # Y pressed → cycle camera view forward
    view_prev         = Signal()          # X pressed → cycle camera view backward

    def __init__(self, parent=None):
        super().__init__(parent)
        self._stop_event = threading.Event()

    # ── Helpers to read private state from PixhawkBridge ──────────────────── #
    # PixhawkBridge uses Python name-mangling (__attr → _ClassName__attr).
    # We read those here so the original class stays untouched.

    @staticmethod
    def _pix_connected(pix: PixhawkBridge) -> bool:
        return pix._PixhawkBridge__connected

    @staticmethod
    def _pix_armed(pix: PixhawkBridge) -> bool:
        return bool(pix.sent_armed)   # sent_armed is public

    @staticmethod
    def _pix_mode(pix: PixhawkBridge) -> str:
        return pix.sent_mode          # sent_mode is public

    # ── QThread entry point ───────────────────────────────────────────────── #
    def run(self):
        # --- instantiate original objects ---
        ctrl   = Controller()
        pix    = PixhawkBridge()
        jetson = JetsonGripperClient()

        # --- start their background threads (same as main.py) ---
        pix_thread    = threading.Thread(target=pix.run,    daemon=True)
        jetson_thread = threading.Thread(target=jetson.run, daemon=True)
        pix_thread.start()
        jetson_thread.start()

        # --- wait for controller (blocking until found) ---
        self.status_changed.emit("Waiting for Xbox 360 controller")
        ctrl.connect()
        self.status_changed.emit("Controller connected")
        self.controller_changed.emit(True)

        dt = 1.0 / LOOP_HZ

        # --- previous-state cache for change detection ---
        prev_connected  = False
        prev_armed      = False
        prev_mode       = ""
        prev_gain       = None
        prev_gripper_a  = None
        prev_gripper_b  = None
        prev_joy_present= True   # connect() guarantees it's present at start

        while not self._stop_event.is_set():
            t0 = time.time()

            # ── read controller ──────────────────────────────────────────── #
            msg = ctrl.read()

            if msg:
                # forward to Pixhawk bridge (unchanged call signature)
                pix.update(
                    throttle = msg["throttle"],
                    yaw      = msg["yaw"],
                    forward  = msg["forward"],
                    lateral  = msg["lateral"],
                    arm      = msg["arm"],
                    mode     = msg["mode"],
                )

                # forward gripper state to Jetson
                jetson.update(
                    gripper_a = msg["gripper_a"],
                    gripper_b = msg["gripper_b"],
                )

                # ── detect gain change ────────────────────────────────────── #
                gain = msg.get("gain")
                if gain is not None and gain != prev_gain:
                    prev_gain = gain
                    self.gain_changed.emit(gain)
                    self.status_changed.emit(f"Gain {gain} percent")

                # ── detect gripper change ─────────────────────────────────── #
                ga, gb = msg["gripper_a"], msg["gripper_b"]
                if ga != prev_gripper_a or gb != prev_gripper_b:
                    prev_gripper_a, prev_gripper_b = ga, gb
                    self.gripper_changed.emit(ga, gb)
                    self.status_changed.emit(
                        f"Gripper A {'open' if ga else 'closed'}, "
                        f"Gripper B {'open' if gb else 'closed'}"
                    )

                # ── detect view cycle buttons ─────────────────────────────── #
                if msg.get("next_view"):
                    self.view_next.emit()

                if msg.get("prev_view"):
                    self.view_prev.emit()

            else:
                # msg is None → joystick was lost mid-session
                joy_present = ctrl._joy is not None
                if joy_present != prev_joy_present:
                    prev_joy_present = joy_present
                    self.controller_changed.emit(joy_present)
                    self.status_changed.emit(
                        "Controller connected" if joy_present else "Controller disconnected"
                    )

            # ── send RC override (same as main.py) ────────────────────────── #
            pix.move_rov()

            # ── poll Pixhawk state changes ────────────────────────────────── #
            connected = self._pix_connected(pix)
            if connected != prev_connected:
                prev_connected = connected
                self.connected_changed.emit(connected)
                self.status_changed.emit(
                    "Pixhawk connected" if connected else "Pixhawk disconnected"
                )

            if connected:
                armed = self._pix_armed(pix)
                if armed != prev_armed:
                    prev_armed = armed
                    self.armed_changed.emit(armed)
                    self.status_changed.emit("Armed" if armed else "Disarmed")

                mode = self._pix_mode(pix)
                if mode and mode != prev_mode:
                    prev_mode = mode
                    self.mode_changed.emit(mode)
                    labels = {
                        "MANUAL":    "Manual mode",
                        "STABILIZE": "Stabilize mode",
                        "ALT_HOLD":  "Depth hold mode",
                    }
                    self.status_changed.emit(labels.get(mode, f"Mode {mode}"))

            # ── timing ───────────────────────────────────────────────────── #
            elapsed = time.time() - t0
            time.sleep(max(0.0, dt - elapsed))

        # ── clean shutdown ────────────────────────────────────────────────── #
        pix.stop()
        jetson.stop()
        ctrl.stop()
        self.status_changed.emit("ROV stopped")

    def stop(self):
        """Signal the run loop to exit, then call wait() from the GUI thread."""
        self._stop_event.set()