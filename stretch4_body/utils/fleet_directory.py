"""Nominal stand-in fleet directory for machines that are not the robot."""

import logging
import os
import tempfile
from pathlib import Path

NOMINAL_FLEET_PATH = Path(tempfile.gettempdir()) / "stretch4_body_nominal_fleet"
NOMINAL_FLEET_ID = "stretch-se4-nominal"

logger = logging.getLogger(__name__)


def ensure_fleet_directory(model_name: str = "SE4", tool_name: str | None = None) -> Path:
    """
    Write and export a nominal fleet directory if HELLO_FLEET_PATH/HELLO_FLEET_ID are unset.

    Must run before RobotParams is imported. The resulting parameters are uncalibrated.

    Args:
        model_name: Robot model, selecting robot_params_<model_name>.
        tool_name: End of arm to declare. None uses the model's default tool.

    Returns:
        The fleet directory in use.
    """
    fleet_path, fleet_id = os.environ.get("HELLO_FLEET_PATH"), os.environ.get("HELLO_FLEET_ID")
    if fleet_path and fleet_id:
        return Path(fleet_path) / fleet_id

    directory = NOMINAL_FLEET_PATH / NOMINAL_FLEET_ID
    directory.mkdir(parents=True, exist_ok=True)
    # The logging config's file handler fails if this directory is missing.
    (NOMINAL_FLEET_PATH / "log" / "stretch_body_logger").mkdir(parents=True, exist_ok=True)

    tool_line = f"  tool: {tool_name}\n" if tool_name else ""
    (directory / "stretch_configuration_params.yaml").write_text(
        "robot:\n"
        f"  model_name: {model_name}\n"
        f"{tool_line}"
        "  batch_name: nominal\n"
        "  serial_no: nominal\n"
    )
    (directory / "stretch_user_params.yaml").write_text("{}\n")

    os.environ["HELLO_FLEET_PATH"] = str(NOMINAL_FLEET_PATH)
    os.environ["HELLO_FLEET_ID"] = NOMINAL_FLEET_ID
    logger.warning(f"HELLO_FLEET_PATH/HELLO_FLEET_ID not set; using nominal {model_name} parameters from {directory}.")
    return directory


def is_nominal_fleet_directory() -> bool:
    """
    Report whether the fleet variables point at the nominal stand-in.

    Returns:
        True if HELLO_FLEET_PATH/HELLO_FLEET_ID name the stand-in.
    """
    fleet_path, fleet_id = os.environ.get("HELLO_FLEET_PATH"), os.environ.get("HELLO_FLEET_ID")
    if not fleet_path or fleet_id != NOMINAL_FLEET_ID:
        return False
    return Path(fleet_path).resolve() == NOMINAL_FLEET_PATH.resolve()
