# Go2 Patrol (Qt 6 / C++)

Occupancy-grid map (.yaml + .pgm) with the Unitree Go2, its trail and live lidar points.
A patrol zone (4 corners) draws a QGC-style survey path that can be published as
`nav_msgs/Path`. Lidar and odometry still arrive over WiFi as UDP/JSON.

No GPS: place the dog once on the map, then live UDP odom from the Go2
(`type:odom` on port 5005) moves it by the same deltas (robot frame).

## Patrol
1. Load a map (the grid stays visible behind the zone).
2. **Poser la zone**, click four corners, drag a number to move it. Right-drag pans.
3. Spacing, margin and angle rebuild the magenta lawnmower path. It starts at the end closest to the dog.
4. **Envoyer le chemin** sends the path as **UDP JSON** to the Go2
   (`192.168.23.251:5006`). Poses are converted to the dog's frame at send
   time (`frame_id: robot_start`): the Go2 treats its current odom as origin,
   so map↔odom mismatch no longer sends it into a wall.

```json
{"type":"path","frame_id":"robot_start","seq":1,"poses":[{"x":0.5,"y":0.0,"theta":0.0}, ...]}
```

On the dog: `ros2 launch go2_patrol_control patrol.launch.py`
(listens path UDP `:5006`, streams odom back to the PC `:5005`).
Enable **Start listening** on the GUI (port 5005).

Build needs Qt 6 (Widgets, Network). ROS 2 Jazzy is picked up from `/opt/ros/jazzy` when present;
without it the path is drawn but not published.

## Build (Qt Creator)
1. File > Open File or Project > select `CMakeLists.txt`, pick a Qt 6 kit (needs Widgets + Network).
2. (Optional) Projects > Run > Command line arguments: `--map /path/to/test_map.yaml --port 5005`
3. Build and run.

## Test without a robot
```
python3 robot_simulator.py          # first run creates test_map.yaml / test_map.pgm
```
1. Start `lidar_viewer` with `--map <path>/test_map.yaml` (or use "Load map...").
2. Run the simulator. A robot should wander the map; red points must line up with the walls.
3. Try `python3 robot_simulator.py --odom-noise 0.03`: the robot drifts and the red points
   gradually stop matching the walls -> that is dead-reckoning drift (expected, odometry only).
4. Simulator on another machine: `--host <PC IP>`; allow UDP 5005 in the PC firewall.

## Protocol (one JSON object per UDP datagram, default port 5005)
```
{"type":"reset","x":1.5,"y":1.5,"theta":0.0}
    Absolute pose in map frame (m, m, rad). Send once at startup (or any time you re-localise).

{"type":"odom","dx":0.025,"dy":0.0,"dtheta":0.003}
    Motion SINCE THE PREVIOUS odom message, in the robot frame:
    dx forward (m), dy left (m), dtheta CCW (rad). The viewer integrates these.

{"type":"scan","angle_min":0.0,"angle_inc":0.01745,"range_min":0.05,"range_max":8.0,
 "ranges":[1.21,1.22,0,...]}
    Ranges in metres, robot frame (angle 0 = forward, CCW positive). 0 = no return.
    "angle_max" can replace "angle_inc". If both are missing a full 360 deg sweep is assumed.
```
Notes:
- Lidar is assumed to be at the robot centre, with its 0 angle pointing forward.
  If not, fix angle_min / rotate on the robot side.
- A JSON scan of ~360 points is ~2-3 KB, i.e. bigger than one WiFi MTU (IP fragments it). That is
  fine on a good link; if packets get lost, reduce points or split the scan into two datagrams.
- Mouse: drag = pan, wheel = zoom, double-click = fit map.
- Map image: ROS convention, row 0 = top, `origin` = world position of bottom-left pixel,
  `negate` honoured, origin yaw ignored.
