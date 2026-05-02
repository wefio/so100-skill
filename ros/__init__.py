"""Robot-specific configurations for different arm models."""

from .robot_config import AnalyticIK, RobotConfig, load_robot_config

# Backward compatibility
def _load_so100():
    config, ik_class = load_robot_config("so100")
    return config, ik_class

def _load_so101():
    config, ik_class = load_robot_config("so101")
    return config, ik_class

SO100Config = lambda: _load_so100()[0]
SO100AnalyticIK = AnalyticIK
SO101Config = lambda: _load_so101()[0]
SO101AnalyticIK = AnalyticIK

__all__ = [
    "RobotConfig",
    "AnalyticIK",
    "load_robot_config",
    "SO100Config",
    "SO100AnalyticIK",
    "SO101Config",
    "SO101AnalyticIK",
]
