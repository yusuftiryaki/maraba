"""robot_missions (ROS-free) is a sibling package the agent imports (site
reading, the transit check). With ROS sourced it is installed; in the `unit`
stage (PYTHONPATH stripped) it comes from the source tree."""

import os
import sys

try:
    import robot_missions  # noqa: F401
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "robot_missions"))
