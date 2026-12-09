

from __future__ import annotations

import logging

logger = logging.getLogger(__name__)
import threading
import time
from enum import Enum

from alab_control._base_arduino_device import BaseArduinoDevice
from alab_control.shaker_with_motor_controller.motor_controller import (
    DiscreteSpeedProfileGenerator,
    MotorController,
)

kp = 0.6
ki = 2.112
kd = 0.003409090909090909
integral_contribution_limit = 1.0


class ShakerWMCState(Enum):
    STARTING = "STARTING"
    STOPPING = "STOPPING"
    ON = "ON"
    OFF = "OFF"


class SystemState(Enum):
    RUNNING = "RUNNING"
    IDLE = "IDLE"
    ERROR = "ERROR"


class GripperWMCState(Enum):
    OPEN = "OPEN"
    CLOSE = "CLOSE"


class ShakerWMCError(Exception):
    """
    Errors returned from shaker APIs
    """


class ShakerWMC(BaseArduinoDevice):
    """
    DASH vertical shaker: Arduino gripper over Ethernet, mill motor over Phidget USB.
    """

    FREQUENCY = 51  # the frequency of the shaker

    # One extra /more step past the old default of 2. A force stop at mag 1247
    # then reaches about 1202, still above the floor. Used by every AlabOS grip.
    DEFAULT_TIGHTEN_STEPS = 3
    # One 15 us step tighter than the old 1200 floor. A close that never trips
    # the force sensor holds here instead of being refused at 1200.
    MAG_MIN_US = 1185

    # FSR is ~1000 unloaded. Arduino may stop close on a small relative drop
    # (FORCE_DROP_DELTA) well above the old Python absolute limit of 200, which
    # rejected valid grips. Only treat near-unloaded readings as a lost grip.
    FORCE_UNLOADED_MIN = 900

    ENDPOINTS = {
        "close gripper": "/gripper-close",
        "open gripper": "/gripper-open",
        "tighten gripper": "/more",
        "set mag min": "/magmin/",
        "state": "/state",
        "reset": "/reset",
    }

    def __init__(self, ip_address: str, port: int = 80):
        super().__init__(ip_address, port)
        self.motor_controller = MotorController(dt=0.1)
        self.motor_controller.set_controller(kp, ki, kd, integral_contribution_limit)
        self.stop_event = threading.Event()  # Stop event for clean shutdown
        # Optional force-feedback trace. When active (start_trace called), every
        # get_state() poll is recorded with a phase label. This is OFF by default
        # and never changes motion; it only observes the /state replies the close/
        # tighten/shake loops already make, so the recorded trajectory matches
        # exactly what the firmware did. The caller (e.g. the AlabOS Shaker device)
        # decides where/if to persist the rows returned by stop_trace().
        self._trace_rows: list | None = None
        self._trace_phase: str = ""

    def start_trace(self):
        """Begin recording every get_state() poll until stop_trace()."""
        self._trace_rows = []
        self._trace_phase = ""

    def set_trace_phase(self, phase: str):
        """Label subsequent recorded polls (e.g. 'closing', 'tighten', 'shaking')."""
        self._trace_phase = phase

    def stop_trace(self) -> list:
        """Stop recording and return the collected rows (possibly empty)."""
        rows = self._trace_rows or []
        self._trace_rows = None
        self._trace_phase = ""
        return rows

    def _record_state(self, response):
        if self._trace_rows is None or not isinstance(response, dict):
            return
        row = {
            "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime()),
            "unix_s": f"{time.time():.3f}",
            "phase": self._trace_phase,
        }
        row.update({str(k): v for k, v in response.items()})
        self._trace_rows.append(row)

    def get_state(self):
        """
        Get current status of the shaker machine and the gripper.

        Each call tries GET /state immediately. A failure waits 30 seconds
        and tries again until one hour has passed. The first successful
        reply returns immediately.
        """
        wait_sec = 30
        give_up_sec = 60 * 60
        deadline = time.time() + give_up_sec
        attempt = 0
        while True:
            attempt += 1
            try:
                response = self.send_request(
                    self.ENDPOINTS["state"],
                    suppress_error=True,
                    timeout=10,
                    max_retries=1,
                )
            except Exception as exc:
                remaining = deadline - time.time()
                if remaining <= 0:
                    raise
                wait = min(float(wait_sec), remaining)
                print(
                    f"  /state failed ({exc}). Waiting {wait:.0f}s then retrying "
                    f"(attempt {attempt}, giving up after 1 hour)...",
                    flush=True,
                )
                time.sleep(wait)
                continue
            time.sleep(1)
            self._record_state(response)
            return response

    def is_gripper_closed(self) -> bool:
        """
        Check if the gripper is closed
        """
        state = self.get_state()
        if GripperWMCState(state["gripper_status"]) == GripperWMCState.CLOSE:
            return True
        return False

    def close_gripper(self, check_force: bool = True):
        """
        Close the gripper to hold the container.

        Arduino firmware still stops the jaws when its FSR limit is hit.
        When check_force is True (default), Python also rejects CLOSE+ERROR or
        near-unloaded force readings. When False, wait for CLOSE then return
        even if the FSR trip never happened (so shaking can still run).
        """
        self.set_trace_phase("closing")
        state = self.get_state()
        if SystemState(state["system_status"]) == SystemState.ERROR:
            logger.warning(
                f"{self.get_current_time()} Arduino in ERROR before grip; resetting"
            )
            self.reset()
            state = self.get_state()

        logger.info(f"{self.get_current_time()} Gripping the container")
        self.send_request(
            self.ENDPOINTS["close gripper"],
            suppress_error=True,
            timeout=10,
            max_retries=3,
        )
        while GripperWMCState(state["gripper_status"]) != GripperWMCState.CLOSE:
            state = self.get_state()
            if SystemState(state["system_status"]) == SystemState.ERROR:
                # Firmware sets CLOSE+ERROR together when max travel is hit
                # without an FSR trip; exit the wait and decide below.
                if GripperWMCState(state["gripper_status"]) == GripperWMCState.CLOSE:
                    break
                if check_force:
                    force = state.get("force_reading")
                    raise ShakerWMCError(
                        f"Shaker machine is in error state. Failed to grip "
                        f"(force_reading={force}). Try reset, then close again."
                    )
                break
            time.sleep(1)

        state = self.get_state()
        force = int(state["force_reading"])
        if not check_force:
            logger.info(
                f"{self.get_current_time()} Close done without force check "
                f"(gripper={state['gripper_status']}, "
                f"system={state['system_status']}, force_reading={force})"
            )
            return

        if force >= self.FORCE_UNLOADED_MIN:
            raise ShakerWMCError(
                f"Gripper reports CLOSE but force_reading={force} still looks "
                f"unloaded (expected a drop well below {self.FORCE_UNLOADED_MIN})."
            )
        if SystemState(state["system_status"]) == SystemState.ERROR:
            # Firmware sets ERROR when close hits MAG_MIN without an FSR trip,
            # even when the jaws are clearly holding (force already dropped a lot).
            # Keep the grip and continue; mill shake is Phidget-side.
            logger.warning(
                f"{self.get_current_time()} Arduino ERROR after close but "
                f"force_reading={force} looks gripped; continuing"
            )
        else:
            logger.info(
                f"{self.get_current_time()} Grip OK "
                f"(force_reading={force}, status={state['system_status']})"
            )

    def tighten_gripper(self, steps: int | None = None):
        """
        After a normal FSR stop, retract a few more MAG_DELTA steps (HTTP /more).

        Requires the sep15+ Arduino sketch that exposes GET /more. One step is a
        small extra squeeze past the force trip; firmware caps pending at 20.
        Default steps = DEFAULT_TIGHTEN_STEPS (3), one step past the old default of 2.
        """
        if steps is None:
            steps = self.DEFAULT_TIGHTEN_STEPS
        steps = max(1, min(int(steps), 20))
        self.set_trace_phase("tighten")
        logger.info(
            f"{self.get_current_time()} Tightening gripper by {steps} extra step(s)"
        )
        for _ in range(steps):
            self.send_request(
                self.ENDPOINTS["tighten gripper"],
                suppress_error=True,
                timeout=10,
                max_retries=3,
            )
        # Each step is ~500 ms on the Arduino; wait until IDLE again.
        deadline = time.time() + max(10.0, steps * 2.0 + 5.0)
        state = self.get_state()
        while time.time() < deadline:
            if SystemState(state["system_status"]) == SystemState.IDLE:
                break
            state = self.get_state()
        logger.info(
            f"{self.get_current_time()} Tighten done "
            f"(mag={state.get('mag')}, force_reading={state.get('force_reading')}, "
            f"status={state.get('system_status')})"
        )
        return state

    def grip_for_shake(
        self,
        *,
        check_force: bool = False,
        tighten_steps: int | None = None,
    ):
        """
        Standard AlabOS shake grip: close jaws, then /more tighten.

        Closes to the 1185 us floor, then DEFAULT_TIGHTEN_STEPS extra /more
        steps (3, one past the old default of 2). Arduino FSR still stops the
        close; Python does not abort on soft force / ERROR after close.
        """
        if tighten_steps is None:
            tighten_steps = self.DEFAULT_TIGHTEN_STEPS
        self._set_mag_min(self.MAG_MIN_US)
        self.close_gripper(check_force=check_force)
        time.sleep(1)
        return self.tighten_gripper(steps=tighten_steps)

    def _set_mag_min(self, mag_min_us: int) -> None:
        """Set the firmware close floor. A power cycle restores the flashed default."""
        try:
            self.send_request(
                f"{self.ENDPOINTS['set mag min']}{int(mag_min_us)}",
                suppress_error=True,
                timeout=5,
                max_retries=2,
            )
        except Exception as exc:
            logger.warning(
                f"{self.get_current_time()} Could not set magMin to {mag_min_us}: {exc}"
            )

    def open_gripper(self, check_force: bool = True):
        """
        Open the gripper to release the container.

        When check_force is False, wait for OPEN (or ERROR) and return without
        validating the unloaded force reading.
        """
        self.set_trace_phase("opening")
        state = self.get_state()
        if SystemState(state["system_status"]) == SystemState.ERROR:
            logger.warning(
                f"{self.get_current_time()} Arduino in ERROR before open; resetting"
            )
            self.reset()
            state = self.get_state()

        logger.info(f"{self.get_current_time()} Releasing the gripper")
        self.send_request(
            self.ENDPOINTS["open gripper"],
            suppress_error=True,
            timeout=10,
            max_retries=3,
        )
        while GripperWMCState(state["gripper_status"]) != GripperWMCState.OPEN:
            state = self.get_state()
            if SystemState(state["system_status"]) == SystemState.ERROR:
                if check_force:
                    raise ShakerWMCError(
                        "Shaker machine is in error state. Failed to release."
                    )
                break
            time.sleep(1)
        if not check_force:
            return
        state = self.get_state()
        force = int(state["force_reading"])
        if force < self.FORCE_UNLOADED_MIN:
            raise ShakerWMCError(
                f"Gripper reports OPEN but force_reading={force} still looks "
                f"loaded (expected >= {self.FORCE_UNLOADED_MIN})."
            )

    def shaking(
        self,
        duration_sec: float,
        frequency: int = FREQUENCY,
        ignore_arduino_error: bool = False,
    ):
        """
        Run the mill for a given duration (seconds) and frequency via Phidget USB.
        Shakes whether or not an object is detected in the gripper.

        Args:
            duration_sec: duration of shaking in seconds.
            frequency: frequency of the shaker in Hz.
            ignore_arduino_error: if True, never abort on Arduino ERROR (use when
                shaking after a close that may not have hit the FSR trip).
        """
        self.set_trace_phase("shaking")
        self.stop_event.clear()
        generator = DiscreteSpeedProfileGenerator(
            acceleration=30.0,
            speed_list=[frequency],
            duration_list=[duration_sec],
            dt=0.01,
        )
        generator.generate_profile()
        time_points = generator.time_points
        speed_values = generator.speed_values
        self.motor_controller.set_speed_profile(time_points, speed_values)
        thread = threading.Thread(target=self.motor_controller.run_profile)
        thread.start()
        try:
            while thread.is_alive():
                if self.stop_event.is_set():
                    self.motor_controller.stop()
                    thread.join(timeout=10)
                    return
                state = self.get_state()
                if SystemState(state["system_status"]) == SystemState.ERROR:
                    if ignore_arduino_error:
                        time.sleep(0.1)
                        continue
                    # Arduino ERROR is usually a grip/FSR false fail; mill is Phidget.
                    # Only abort if the jaws look unloaded while we expect a hold.
                    force = int(state.get("force_reading", 0))
                    grip = GripperWMCState(state["gripper_status"])
                    if grip != GripperWMCState.CLOSE or force >= self.FORCE_UNLOADED_MIN:
                        raise ShakerWMCError(
                            f"Shaker machine is in error state "
                            f"(gripper={grip.value}, force_reading={force})."
                        )
                    logger.warning(
                        f"{self.get_current_time()} Ignoring Arduino ERROR during "
                        f"shake (gripper CLOSE, force_reading={force})"
                    )
                time.sleep(0.1)
        except ShakerWMCError:
            self.motor_controller.stop()
            thread.join(timeout=10)
            raise
        finally:
            self.motor_controller.stop()
            thread.join(timeout=10)
            self.stop_event.clear()

    def close_gripper_and_shake(
        self,
        duration_sec: int,
        frequency: int = FREQUENCY,
        *,
        tighten_steps: int | None = None,
        check_force: bool = False,
    ):
        """
        Grip the container (tight, with /more), shake it, then release it.

        Grip matches cycle_shaker_ignore_force.py: close without Python force
        abort, then DEFAULT_TIGHTEN_STEPS extra /more retracts, then shake
        with ignore_arduino_error so a soft FSR trip does not abort the mill.

        Args:
            duration_sec: duration of shaking in seconds
            frequency: frequency of the shaker in Hz.
            tighten_steps: extra /more steps (default DEFAULT_TIGHTEN_STEPS).
            check_force: passed to close_gripper (default False).
        """
        self.grip_for_shake(check_force=check_force, tighten_steps=tighten_steps)
        time.sleep(3)
        self.shaking(
            duration_sec=duration_sec,
            frequency=frequency,
            ignore_arduino_error=True,
        )
        time.sleep(3)
        self.open_gripper(check_force=False)

    def reset(self):
        """
        Reset the shaker machine
        """
        self.motor_controller.stop()
        self.send_request(self.ENDPOINTS["reset"], timeout=10, max_retries=3)
        time.sleep(8)

    def stop(self):
        """
        Stop the shaker machine.

        Leaves stop_event set so shaking()'s wait loop can see it; that loop
        returns and finishes cleanup. Clearing here raced Ctrl+C shutdown.
        """
        self.stop_event.set()
        self.motor_controller.stop()

    def is_running(self):
        return self.get_state()["system_status"] == SystemState.RUNNING.value
