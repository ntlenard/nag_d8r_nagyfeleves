# Dinamikus oldaltávolság- és holttérfigyelő ROS 2 csomag (`lateral_blind_spot`)

Ez a projekt a Széchenyi István Egyetem (SZE) féléves feladatához készült ROS 2 (`Humble`) csomag, amely 2D LiDAR (`sensor_msgs/msg/LaserScan`) adatok alapján figyeli a jármű vagy mobil robot bal és jobb oldali holtterét, zajszűrt minimális oldaltávolságot számol, figyelmeztető jelzéseket küld, valamint RViz2 vizualizációs markereket publikál.

---

## Rendszerarchitektúra és működés

A csomag két fő ROS 2 csomópontot és egy indító (`launch`) fájlt tartalmaz:

1. **`blind_spot_node`**:
- Feliratkozik a `/scan` (`sensor_msgs/msg/LaserScan`) topicra.
- Szűri a bal oldali (`45° .. 135°`) és jobb oldali (`-135° .. -45°`) szögablakba eső érvényes lézersugarakat.
- A kiugró mérési hibák csökkentésére a $k$ legközelebbi érvényes sugár átlagát (`filter_k_nearest`) számolja.
- Három biztonsági szintre sorolja mindkét oldalt: **`SAFE`**, **`WARNING`** (`<= 1.0 m`), **`CRITICAL`** (`<= 0.5 m`).
- Publikálja a távolságokat, riasztási flageket, összefoglaló státuszt és az RViz2 `MarkerArray` zónákat.
2. **`mock_lidar_node`**:
- Tesztelési és demonstrációs célú 2D LiDAR szimulátor, amely ciklikusan változó oldalsó akadálytávolságokat publikál a `/scan` topicra.

### ROS 2 Topicok

| Topic neve | Üzenettípus | Irány | Leírás |
| :--- | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Bemenet | 2D LiDAR távolságmérések |
| `/blind_spot/left_min_distance` | `std_msgs/msg/Float32` | Kimenet | Bal oldali szűrt minimális távolság [m] |
| `/blind_spot/right_min_distance` | `std_msgs/msg/Float32` | Kimenet | Jobb oldali szűrt minimális távolság [m] |
| `/blind_spot/left_warning` | `std_msgs/msg/Bool` | Kimenet | Bal oldali riasztás (`WARNING` vagy `CRITICAL`) |
| `/blind_spot/right_warning` | `std_msgs/msg/Bool` | Kimenet | Jobb oldali riasztás (`WARNING` vagy `CRITICAL`) |
| `/blind_spot/status_text` | `std_msgs/msg/String` | Kimenet | Szöveges állapot-összefoglaló |
| `/blind_spot/markers` | `visualization_msgs/msg/MarkerArray` | Kimenet | RViz2 3D zónajelzők |

---

## Telepítés és futtatás

### 1. Fordítás (`colcon`)

## Bemutató képek

![Működés közbeni státusz kimenet](img/status_output.png)

## Forráskód (`blind_spot_node.py`)

```python
#!/usr/bin/env python3
"""
Dynamic Lateral Clearance & Blind Spot Monitor Node for ROS 2.

Subscribes to 2D LaserScan messages (/scan), filters left and right blind spot
angular sectors, applies noise-resistant minimum distance estimation, and
publishes clearance distances, warning flags, and RViz2 visual markers.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from visualization_msgs.msg import Marker, MarkerArray


class BlindSpotMonitorNode(Node):
    """Monitors left and right lateral clearance zones from 2D LiDAR data."""

    def __init__(self):
        super().__init__('blind_spot_node')

        # Declare configurable ROS 2 parameters
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('warn_distance', 1.0)       # Yellow alert threshold [m]
        self.declare_parameter('crit_distance', 0.5)       # Red alert threshold [m]
        self.declare_parameter('left_min_deg', 45.0)       # Left blind spot start angle [deg]
        self.declare_parameter('left_max_deg', 135.0)      # Left blind spot end angle [deg]
        self.declare_parameter('right_min_deg', -135.0)    # Right blind spot start angle [deg]
        self.declare_parameter('right_max_deg', -45.0)     # Right blind spot end angle [deg]
        self.declare_parameter('filter_k_nearest', 3)      # Average of k nearest rays for noise filtering

        scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value

        # Subscriber
        self.scan_sub = self.create_subscription(
            LaserScan,
            scan_topic,
            self.scan_callback,
            10
        )

        # Publishers
        self.left_dist_pub = self.create_publisher(Float32, '/blind_spot/left_min_distance', 10)
        self.right_dist_pub = self.create_publisher(Float32, '/blind_spot/right_min_distance', 10)
        self.left_warn_pub = self.create_publisher(Bool, '/blind_spot/left_warning', 10)
        self.right_warn_pub = self.create_publisher(Bool, '/blind_spot/right_warning', 10)
        self.status_pub = self.create_publisher(String, '/blind_spot/status_text', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/blind_spot/markers', 10)

        self.get_logger().info(f'Lateral Blind Spot Monitor started. Listening on: {scan_topic}')

    def _compute_sector_distance(self, msg: LaserScan, min_deg: float, max_deg: float, k: int) -> float:
        """Compute robust minimum distance in an angular sector [min_deg, max_deg]."""
        valid_ranges = []
        angle = msg.angle_min

        for r in msg.ranges:
            deg = math.degrees(angle)
            # Normalize angle to [-180, 180]
            deg = (deg + 180.0) % 360.0 - 180.0

            if min_deg <= deg <= max_deg:
                if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                    valid_ranges.append(r)

            angle += msg.angle_increment

        if not valid_ranges:
            return float('inf')

        valid_ranges.sort()
        k_samples = valid_ranges[:max(1, min(k, len(valid_ranges)))]
        return sum(k_samples) / len(k_samples)

    def _classify_zone(self, distance: float, warn_dist: float, crit_dist: float) -> str:
        """Return zone safety level: SAFE, WARNING, or CRITICAL."""
        if distance <= crit_dist:
            return 'CRITICAL'
        if distance <= warn_dist:
            return 'WARNING'
        return 'SAFE'

    def _create_side_marker(
        self,
        frame_id: str,
        stamp,
        marker_id: int,
        y_offset: float,
        level: str,
        distance: float
    ) -> Marker:
        """Create an RViz2 Marker representing the left or right lateral zone."""
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = stamp
        marker.ns = 'blind_spot_zones'
        marker.id = marker_id
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.x = 0.0
        marker.pose.position.y = y_offset
        marker.pose.position.z = 0.1
        marker.pose.orientation.w = 1.0

        marker.scale.x = 1.6
        marker.scale.y = 0.35
        marker.scale.z = 0.08

        if level == 'CRITICAL':
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.95, 0.15, 0.15, 0.85
        elif level == 'WARNING':
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.95, 0.75, 0.10, 0.75
        else:
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.15, 0.85, 0.25, 0.55

        return marker

    def scan_callback(self, msg: LaserScan):
        """Process incoming LaserScan message and publish blind spot metrics & markers."""
        warn_dist = self.get_parameter('warn_distance').get_parameter_value().double_value
        crit_dist = self.get_parameter('crit_distance').get_parameter_value().double_value
        left_min_deg = self.get_parameter('left_min_deg').get_parameter_value().double_value
        left_max_deg = self.get_parameter('left_max_deg').get_parameter_value().double_value
        right_min_deg = self.get_parameter('right_min_deg').get_parameter_value().double_value
        right_max_deg = self.get_parameter('right_max_deg').get_parameter_value().double_value
        k_nearest = self.get_parameter('filter_k_nearest').get_parameter_value().integer_value

        left_dist = self._compute_sector_distance(msg, left_min_deg, left_max_deg, k_nearest)
        right_dist = self._compute_sector_distance(msg, right_min_deg, right_max_deg, k_nearest)

        left_level = self._classify_zone(left_dist, warn_dist, crit_dist)
        right_level = self._classify_zone(right_dist, warn_dist, crit_dist)

        # Publish distances
        l_dist_msg = Float32()
        l_dist_msg.data = float(left_dist if math.isfinite(left_dist) else -1.0)
        self.left_dist_pub.publish(l_dist_msg)

        r_dist_msg = Float32()
        r_dist_msg.data = float(right_dist if math.isfinite(right_dist) else -1.0)
        self.right_dist_pub.publish(r_dist_msg)

        # Publish boolean warning flags
        l_warn_msg = Bool()
        l_warn_msg.data = (left_level in ('WARNING', 'CRITICAL'))
        self.left_warn_pub.publish(l_warn_msg)

        r_warn_msg = Bool()
        r_warn_msg.data = (right_level in ('WARNING', 'CRITICAL'))
        self.right_warn_pub.publish(r_warn_msg)

        # Publish summary status string
        status_msg = String()
        status_msg.data = (
            f'LEFT: {left_level} ({left_dist:.2f} m) | '
            f'RIGHT: {right_level} ({right_dist:.2f} m)'
        )
        self.status_pub.publish(status_msg)

        # Publish RViz2 markers
        frame_id = msg.header.frame_id if msg.header.frame_id else 'laser'
        marker_array = MarkerArray()
        marker_array.markers.append(
            self._create_side_marker(frame_id, msg.header.stamp, 0, 0.55, left_level, left_dist)
        )
        marker_array.markers.append(
            self._create_side_marker(frame_id, msg.header.stamp, 1, -0.55, right_level, right_dist)
        )
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = BlindSpotMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```


![3D jármű és holttér-zónák RViz2-ben](img/rviz_3d_vehicle.png)


![Mozgó holttér-figyelő szimuláció](img/blind_spot_sim.gif)

A dokumentáció és a python fájlok a Google Gemini AI-asszisztens segítségével készültek.
