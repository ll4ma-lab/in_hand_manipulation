"""Stand-in for optimization_pkg/scripts/trajectory_pub.py (publishes joint trajectories to ROS)."""

from ._noop import NoOp as trajectoryServer  # noqa: F401
