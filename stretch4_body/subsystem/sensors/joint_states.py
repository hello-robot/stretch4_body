"""Keeps a short history of joint states, so each sensor frame can be matched with the nearest one."""
import logging
import threading
import time
from collections import deque
from collections.abc import Callable

import zmq

from stretch4_body.core.client_server import connect_status_socket
from stretch4_body.subsystem.sensors.sync import Sample, to_monotonic

logger = logging.getLogger(__name__)

HISTORY_S = 2.0

_JOINT_FIELDS = ("pos", "vel", "effort", "force", "pos_pct", "pos_mm")
_BASE_FIELDS = ("x", "y", "theta", "x_vel", "y_vel", "theta_vel")


def extract_joint_states(status: dict) -> dict:
    """The joint positions, velocities and efforts in a status message, under their `robot.status` names.

    End-of-arm joints are flattened next to the arm and lift. Which gripper shows up, `stretch_gripper`
    (with `pos_pct`) or `parallel_gripper` (with `pos_mm`), depends on the tool the robot has fitted.
    """
    joints = {}
    for name in ("lift", "arm"):
        if name in status:
            joints[name] = {field: status[name][field] for field in _JOINT_FIELDS if field in status[name]}
    for name, joint in status.get("end_of_arm", {}).items():
        if isinstance(joint, dict) and "pos" in joint:
            joints[name] = {field: joint[field] for field in _JOINT_FIELDS if field in joint}
    if "omnibase" in status:
        base = status["omnibase"]
        joints["omnibase"] = {field: base[field] for field in _BASE_FIELDS if field in base}
    return joints


def _measurement_time(status: dict) -> float:
    """When the server read the joints, as monotonic time.

    The server stamps that itself. The time the message arrived here would be off by however long this
    process was busy with images.
    """
    stamps = [status[name].get("timestamp_pc", 0.0) for name in ("lift", "arm") if name in status]
    return to_monotonic(max(stamps)) if any(stamps) else time.monotonic()


class JointStateHistory:
    """Records the Stretch Body Server's status messages (100 Hz) in the background.

    It has its own subscription, so it neither takes messages from `robot.pull_status()` nor needs the
    user to call it.
    """

    def __init__(self, on_update: Callable[[], None]):
        self._on_update = on_update
        self._samples: deque[Sample] = deque()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self):
        if self._thread is None:
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="SensorJointStates", daemon=True)
            self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._samples.clear()

    def nearest(self, timestamp: float, max_skew_s: float) -> Sample | None:
        """The sample nearest `timestamp`, or None until one from after it has arrived."""
        samples = list(self._samples)
        if not samples or samples[-1].timestamp < timestamp:
            return None
        best = min(samples, key=lambda sample: abs(sample.timestamp - timestamp))
        return best if abs(best.timestamp - timestamp) <= max_skew_s else None

    def has_recent(self, max_age_s: float = 0.5) -> bool:
        samples = list(self._samples)
        return bool(samples) and time.monotonic() - samples[-1].timestamp <= max_age_s

    def _run(self):
        context = zmq.Context()
        try:
            # Reading every message keeps the history complete even when this thread gets held up.
            socket = connect_status_socket(context, latest_only=False)
            while not self._stop.is_set():
                if not socket.poll(100):
                    continue
                status = socket.recv_pyobj()
                measured_at = _measurement_time(status)
                if self._samples and measured_at <= self._samples[-1].timestamp:
                    continue
                self._samples.append(Sample(measured_at, extract_joint_states(status)))
                while measured_at - self._samples[0].timestamp > HISTORY_S:
                    self._samples.popleft()
                self._on_update()
        except Exception:
            logger.exception("Stopped recording joint states.")
        finally:
            context.destroy(linger=0)
