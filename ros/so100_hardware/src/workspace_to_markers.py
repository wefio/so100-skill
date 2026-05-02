#!/usr/bin/env python3
"""
Publish SO100 dexterous workspace as RViz markers.

Visualizes the precomputed workspace.json as a heatmap of sphere markers,
colored by dexterity (red=low, green=high) and scaled by coverage.

Usage:
  # Start RViz with so100_hardware:
  ros2 launch so100_hardware so100_hardware.launch.py use_hardware:=false
  # Then run:
  python3 workspace_to_markers.py
  python3 workspace_to_markers.py --scale-factor 2.0   # bigger spheres
  python3 workspace_to_markers.py --show-arrows        # include direction arrows
  python3 workspace_to_markers.py --frame world         # specify frame
"""
import argparse
import json
import math
import os
import sys

# ── Locate workspace.json ────────────────────────────────────────────────────
HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_WORKSPACE = os.path.join(HERE, "workspace.json")

try:
    import rclpy
    from rclpy.node import Node
    from visualization_msgs.msg import Marker, MarkerArray
except ImportError:
    print("ERROR: ROS2 / visualization_msgs not available. Run inside a ROS2 workspace.")
    sys.exit(1)


def lerp(a, b, t):
    """Linear interpolate between a and b."""
    return a + (b - a) * t


def dexterity_to_color(dex, max_dex):
    """Map dexterity to RGBA color: red(1,0,0) → yellow(1,1,0) → green(0,1,0).

    Alpha = 0.8 for good visibility.
    When max_dex==1 (no gradient possible), all valid positions are yellow-green.
    """
    if max_dex <= 1:
        # Fixed: yellow-green for all valid positions
        return (0.3, 1.0, 0.1, 0.8)

    t = (dex - 1) / (max_dex - 1)

    if t < 0.5:
        # Red → Yellow
        s = t * 2.0
        r, g, b = 1.0, lerp(0.0, 1.0, s), 0.0
    else:
        # Yellow → Green
        s = (t - 0.5) * 2.0
        r, g, b = lerp(1.0, 0.0, s), 1.0, 0.0

    return (r, g, b, 0.8)


def orientation_label(av):
    """Map an approach vector to a human-readable label for arrow ns."""
    ax, ay, az = round(av[0], 1), round(av[1], 1), round(av[2], 1)
    if az < -0.5:
        return "top"
    if ay < -0.5:
        return "front"
    if ax > 0.5:
        return "left"
    if ax < -0.5:
        return "right"
    if az > 0.5:
        return "bottom"
    if ay > 0.5:
        return "back"
    return "other"


class WorkspaceMarkerPublisher(Node):
    def __init__(self, workspace_path, scale_factor=1.0,
                 show_arrows=False, frame_id="world",
                 marker_topic="/workspace_markers",
                 ns="dexterous_ws"):
        super().__init__("workspace_marker_publisher")

        self.pub = self.create_publisher(MarkerArray, marker_topic, 1)
        self.scale_factor = scale_factor
        self.show_arrows = show_arrows
        self.frame_id = frame_id
        self.ns = ns
        self.marker_id = [0]  # mutable counter via list

        # Load workspace data
        with open(workspace_path) as f:
            self.data = json.load(f)
        self.table = self.data.get("table", {})
        self.res = self.data.get("resolution", 0.03)
        self.orientations = self.data.get("orientations", [])
        self.workspace_def = self.data.get("workspace", {})

        # Compute global max dexterity
        self.max_dex = max(
            (v.get("dexterity", 0) for v in self.table.values()),
            default=1
        )
        self.min_dex = 1  # Only positions with dexterity >= 1 are published

        self.get_logger().info(
            f"Loaded {len(self.table)} grid points, max dexterity={self.max_dex}")

        self.timer = self.create_timer(1.0, self._publish)

    def _next_id(self):
        """Thread-safe auto-increment marker ID."""
        idx = self.marker_id[0]
        self.marker_id[0] += 1
        return idx

    def _publish_sphere(self, x, y, z, dex):
        """Create a sphere marker for a valid grid point."""
        scale = self.res * 0.4 * self.scale_factor * math.sqrt(dex / max(self.max_dex, 1))
        scale = max(0.008, min(scale, 0.06))  # clamp: 8mm min, 60mm max

        r, g, b, a = dexterity_to_color(dex, self.max_dex)

        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = self.ns
        marker.id = self._next_id()
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z
        marker.pose.orientation.w = 1.0
        marker.scale.x = scale
        marker.scale.y = scale
        marker.scale.z = scale
        marker.color.r = r
        marker.color.g = g
        marker.color.b = b
        marker.color.a = a
        marker.lifetime.sec = 0  # persistent
        return marker

    def _publish_arrow(self, x, y, z, av, valid, ori_idx):
        """Create an arrow marker showing a valid approach direction."""
        # Arrow length proportional to approach distance
        arrow_len = self.data.get("approach_distance", 0.06) * 0.8 * self.scale_factor
        shaft_dia = 0.003
        head_dia = 0.006

        # Normalize approach vector
        ln = math.sqrt(av[0]**2 + av[1]**2 + av[2]**2)
        if ln < 1e-9:
            return None
        nx, ny, nz = av[0]/ln, av[1]/ln, av[2]/ln

        # Arrow points from pre-grasp → grasp, so direction = -av
        dx, dy, dz = -nx, -ny, -nz

        # Compute quaternion rotating (0,1,0) → (dx,dy,dz)
        # (arrow default direction is +X in older msgs, but we'll use Y-aligned)
        # For Marker arrows: direction field is the axis
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = f"{self.ns}_arrows"
        marker.id = self._next_id()
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        # Start: pre-grasp position (offset back along approach)
        pg_dist = self.data.get("approach_distance", 0.06)
        marker.points.append(self._make_point(
            x - nx * pg_dist * 0.5,
            y - ny * pg_dist * 0.5,
            z - nz * pg_dist * 0.5))
        # End: grasp position
        marker.points.append(self._make_point(x, y, z))

        marker.scale.x = shaft_dia  # shaft diameter
        marker.scale.y = head_dia   # head diameter
        marker.scale.z = 0.0        # unused for ARROW

        # Color: green if pre_grasp works, yellow if only grasp
        cr, cg, cb = 0.0, 0.8, 0.0  # green
        marker.color.r = cr
        marker.color.g = cg
        marker.color.b = cb
        marker.color.a = 0.6
        marker.lifetime.sec = 0
        return marker

    def _make_point(self, x, y, z):
        """Create a Point message."""
        from geometry_msgs.msg import Point
        return Point(x=x, y=y, z=z)

    def _publish(self):
        """Publish full marker array (called periodically)."""
        markers = []

        for key, entry in self.table.items():
            dex = entry.get("dexterity", 0)
            if dex < self.min_dex:
                continue

            # Parse grid key back to position
            parts = key.split("_")
            if len(parts) != 3:
                continue
            try:
                x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
            except ValueError:
                continue

            # Sphere
            sphere = self._publish_sphere(x, y, z, dex)
            markers.append(sphere)

            # Optional: per-orientation arrows
            if self.show_arrows:
                for oi_str, info in entry.items():
                    if oi_str in ("dexterity",):
                        continue
                    try:
                        oi = int(oi_str)
                    except ValueError:
                        continue
                    if not info.get("grasp", False):
                        continue
                    av_data = self.orientations[oi] if oi < len(self.orientations) else None
                    if av_data is None:
                        continue
                    av = av_data.get("approach_vector", [0, -1, 0])
                    arrow = self._publish_arrow(x, y, z, av, info, oi)
                    if arrow:
                        markers.append(arrow)

        # Publish delete for all old markers first (reset)
        if self.marker_id[0] > 50000:  # safety: reset if too many
            delete_all = MarkerArray()
            delete_marker = Marker()
            delete_marker.action = Marker.DELETEALL
            delete_all.markers.append(delete_marker)
            self.pub.publish(delete_all)
            self.marker_id[0] = 0
            self.get_logger().info("Marker count reset (safety)")
            return

        # Always publish DELETEALL first for clean slate, then ADD
        delete_all = MarkerArray()
        delete_marker = Marker()
        delete_marker.action = Marker.DELETEALL
        delete_all.markers.append(delete_marker)

        add_array = MarkerArray()
        for m in markers:
            add_array.markers.append(m)

        self.pub.publish(delete_all)
        self.pub.publish(add_array)


def main():
    parser = argparse.ArgumentParser(
        description="Publish SO100 dexterous workspace as RViz markers")
    parser.add_argument("--workspace", default=DEFAULT_WORKSPACE,
                        help=f"Path to workspace.json (default: {DEFAULT_WORKSPACE})")
    parser.add_argument("--scale-factor", type=float, default=1.0,
                        help="Multiplier for sphere size (default: 1.0)")
    parser.add_argument("--show-arrows", action="store_true",
                        help="Also show approach direction arrows")
    parser.add_argument("--frame", default="world",
                        help="TF frame ID (default: world)")
    parser.add_argument("--topic", default="/workspace_markers",
                        help="Marker topic (default: /workspace_markers)")
    parser.add_argument("--ns", default="dexterous_ws",
                        help="Marker namespace (default: dexterous_ws)")
    parser.add_argument("--once", action="store_true",
                        help="Publish once and exit (for debugging)")
    args = parser.parse_args()

    if not os.path.exists(args.workspace):
        print(f"ERROR: workspace.json not found at {args.workspace}")
        print("  Run: python3 precompute_workspace.py  (requires MoveIt running)")
        sys.exit(1)

    # Quick summary
    with open(args.workspace) as f:
        data = json.load(f)
    table = data.get("table", {})
    max_dex = max((v.get("dexterity", 0) for v in table.values()), default=0)
    n_valid = sum(1 for v in table.values() if v.get("dexterity", 0) > 0)
    total = len(table)
    print(f"Workspace: {n_valid}/{total} valid positions, max dexterity={max_dex}")
    print(f"Frame: {args.frame}, Topic: {args.topic}, NS: {args.ns}")
    print(f"Scale: x{args.scale_factor}, Arrows: {args.show_arrows}")

    rclpy.init()
    node = WorkspaceMarkerPublisher(
        workspace_path=args.workspace,
        scale_factor=args.scale_factor,
        show_arrows=args.show_arrows,
        frame_id=args.frame,
        marker_topic=args.topic,
        ns=args.ns,
    )

    if args.once:
        node._publish()
        print("Published once.")
    else:
        print(f"Publishing workspace markers to {args.topic}... "
              "Keep this running while RViz is open.")
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
