# depth_floor_filter

A ROS 2 node that finds the floor in a depth sensor's point cloud and picks out
what stands on it. It works out the floor's angle in every picture, so a robot
that wobbles doesn't see the floor as an obstacle.

It was written for a MaixSense A010 mounted low on the front of a small robot,
but takes any point cloud with one point per pixel.

## Running it

    ros2 run depth_floor_filter floor_filter

It needs a transform from the sensor to `base_frame` (x forward, y left, z up).
However the sensor is turned, put the rotation in that transform.

| Topic | |
|---|---|
| `cloud` (in) | The sensor's points |
| `~/obstacles` | Points standing on the floor |
| `~/clearing` | Every point in range, for clearing old obstacles. Not sent when no floor is found |
| `~/floor` | x: sideways slope (degrees), y: forward slope (degrees), z: height error (m). NaN when no floor is found |

Heights in both clouds are measured from the floor that was found, with the
robot's lean taken out.

## Settings

These can be changed while it runs, apart from `base_frame`.

| Setting | Default | |
|---|---|---|
| `base_frame` | `base_link` | Robot frame |
| `min_range` | 0.0 | Ignore readings this close to the sensor (m), such as the robot itself |
| `floor_z` | 0.0 | Normal height of the floor in that frame (m) |
| `obstacle_height` | 0.03 | Further than this above the floor is an obstacle (m) |
| `max_height` | 0.5 | Ignore anything higher (m) |
| `max_range` | 1.5 | Ignore anything further away (m) |
| `max_tilt_deg` | 6.0 | Most the robot leans, plus mounting error |
| `max_offset` | 0.02 | Most the floor height can be out at the robot's origin (m) |
| `fallback_tilt_deg` | 3.0 | When no floor is found, extra height allowed per metre, as an angle |

The rest are described in `depth_floor_filter/floor.py`.

If the floor can't be found, because something is blocking it, the node uses its
normal position and raises the cutoff with distance.

## Using it with Nav2

Give it a costmap layer of its own. In the lidar's layer, the lidar would see
over low obstacles and clear them. Use `~/obstacles` for marking only and
`~/clearing` for clearing only, and set `sensor_frame` to the depth sensor's
frame on both so clearing starts from the sensor.

## What it can't do

- See cables, thin edges, or anything lower than `obstacle_height`
- Reliably spot drops such as stairs
- Clear an old obstacle where the sensor gets no reading at all

## Tests

    python3 -m pytest test

These use a simulated sensor on a wobbling robot (`test/simulator.py`).
