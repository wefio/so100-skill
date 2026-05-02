"""URDF joint limit utilities — shared by bridge, sim_executor, so100_tools.

Provides:
  - load_urdf_limits(source): Parse joint limits from URDF (file path or XML string)
  - clamp_joints(joints, limits): Clamp joint values to physical limits
  - load_default_limits(): Load from the standard URDF file
"""
import os
import xml.etree.ElementTree as ET


def load_urdf_limits(source: str) -> dict[str, tuple[float, float]]:
    """Parse joint limits from URDF.

    Args:
        source: Either a file path (if file exists) or URDF XML string.
    Returns:
        {joint_name: (lower, upper)} in radians. Missing limits default to -inf/inf.
    """
    try:
        if os.path.isfile(source):
            root = ET.parse(source).getroot()
        else:
            root = ET.fromstring(source)
        limits = {}
        for joint in root.iter("joint"):
            jname = joint.get("name")
            limit_elem = joint.find("limit")
            if jname and limit_elem is not None:
                lo = float(limit_elem.get("lower", "-inf"))
                hi = float(limit_elem.get("upper", "inf"))
                limits[jname] = (lo, hi)
        return limits
    except Exception as e:
        print(f"[urdf_utils] WARNING: Failed to load limits from '{source[:60]}...': {e}")
        return {}


def clamp_joints(joints: dict[str, float], limits: dict[str, tuple[float, float]]) -> dict[str, float]:
    """Clamp joint values to physical limits."""
    clamped = {}
    for name, val in joints.items():
        lo, hi = limits.get(name, (-float("inf"), float("inf")))
        clamped[name] = max(lo, min(hi, val))
    return clamped


# Default URDF path — try source tree first, then install tree
_SRC_URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "so100_sim_visual_urdf.urdf")
_INSTALL_URDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "share", "so100_hardware", "config", "so100_sim_visual_urdf.urdf")
_DEFAULT_URDF = _SRC_URDF if os.path.isfile(_SRC_URDF) else _INSTALL_URDF


def load_default_limits() -> dict[str, tuple[float, float]]:
    """Load limits from the default URDF file."""
    return load_urdf_limits(_DEFAULT_URDF)
