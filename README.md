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

## Bemutató képek

![Működés közbeni státusz kimenet](img/status_output.png)
