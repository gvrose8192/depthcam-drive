# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a ROS 2 package (`depth_cam_drive`) that implements a finite state machine for robot movement with depth camera-based obstacle avoidance. The robot executes a sequence: **Forward** → **Spin 180°** → **Forward (backward)** → **Spin 180° to face original direction**.

### Architecture

The main node (`depth_cam_drive/depth_cam_drive_node.py`) contains:
- A ROS 2 `DepthCamDriveNode` class extending `Node` from rclpy
- Finite state machine with states: WAIT, FORWARD_1, TURN_SPIN, FORWARD_2, FINISH_SPIN, DONE, OBSTACLE_AVOID
- Point cloud parsing for obstacle detection using `struct.unpack()` on raw message data
- Services: `/depth_cam_drive/start`, `/depth_cam_drive/reset`

### State Machine Flow (from README)

1. **WAIT**: Idle state, waits for start trigger
2. **FORWARD_1**: Move forward `move_distance` meters at `linear_speed`
3. **TURN_SPIN**: Spin 180° to reverse direction at `-angular_speed`
4. **FORWARD_2**: Move forward (backward relative to original heading)
5. **FINISH_SPIN**: Spin another 180° to face original direction
6. **DONE**: Completed sequence
7. **OBSTACLE_AVOID**: Emergency state when obstacle detected within `stop_distance`; performs up to `max_spin_attempts` spin checks at ~45° each (~0.8s at `spin_speed`) before giving up

### Key Architecture Decisions

**Point Cloud Parsing**: The code manually parses PointCloud2 messages using struct unpacking on raw byte buffers ([depth_cam_drive_node.py:132-160](file:///home/ubuntu/ros2_ws/src/depthcam-drive/depth_cam_drive/depth_cam_drive_node.py#L132-L160)). This avoids creating new message objects each callback, reducing memory overhead.

**Calibration Offset**: Depth camera is rear-mounted; all Z distances are calibrated by adding `+ 0.4m` offset ([line 172](file:///home/ubuntu/ros2_ws/src/depthcam-drive/depth_cam_drive/depth_cam_drive_node.py#L172)) to adjust from camera position to front bumper reference.

**Polling Frequency**: Timer runs at 100ms intervals (`timer_period = 0.1`) for faster obstacle detection, increased CPU usage compared to original simple_drive_node.

## Build Commands

```bash
# Build the package
colcon build --packages-select depth_cam_drive

# Source the installation
source install/setup.bash

# Run main node
ros2 run depth_cam_drive depth_cam_drive_node

# Run reset service node (separate terminal)
ros2 run depth_cam_drive reset_service_depth_cam
```

## Testing Commands

```bash
# Run all tests
colcon test --packages-select depth_cam_drive

# Run a single test
colcon test --packages-select depth_cam_drive --event-handlers console_direct+ --args --test-name <test_name>

# Check code style (if packages installed)
flake8 depth_cam_drive/
```

## Service API

### Start Movement
```bash
ros2 service call /depth_cam_drive/start std_srvs/srv/Trigger
```

### Reset to WAIT State
```bash
ros2 service call /depth_cam_drive/reset std_srvs/srv/Trigger
```

### Optional: Reset via External Service Node
```bash
ros2 service call reset std_srvs/srv/Trigger
# Triggered from reset_service_depth_cam node
```

## Parameters (with defaults)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `linear_speed` | 0.2 | Forward velocity magnitude (m/s) |
| `angular_speed` | 0.5 | Spin velocity for turns (rad/s) |
| `move_distance` | 1.25 | Distance to travel in forward phases (m) |
| `stop_distance` | 1.1 | Obstacle detection threshold (m, calibrated for rear-mounted camera) |
| `spin_speed` | 1.0 | Spin speed when avoiding obstacles (rad/s) |
| `max_spin_attempts` | 4 | Number of spin attempts before giving up |
| `attempt_timeout` | 2.5 | Seconds between spin attempts |

Set parameters at runtime:
```bash
ros2 param set <node_name> <param_name> <value>
```

## Depth Camera Topic

- **Topic**: `/depth_cam/depth/points`
- **Message Type**: `sensor_msgs/PointCloud2`
- **Required Fields**: `x`, `y`, `z` (in meters)
- **Expected Range**: Z values > 0.2m are valid obstacles after +0.4m calibration

### Debugging Depth Camera
```bash
# Check topic info
ros2 info /depth_cam/depth/points

# View received messages
ros2 topic echo /depth_cam/depth/points --noautorender
```

## Point Cloud Parsing Details

The obstacle detection (`find_closest_obstacle`) method:
1. Parses PointCloud2 message fields to get x, y, z offsets
2. Reads raw byte buffer using struct.unpack('<f', ...) for float32 values
3. Filters invalid points (NaN, infinity, negative)
4. Applies +0.4m calibration offset to Z values
5. Returns closest obstacle distance in forward hemisphere (z > 0.2)

**Important**: Check point format by reading `is_bigendian` or examining point_step. Some sensors output mm scale instead of meters.

## Known Behaviors & Edge Cases

### Spin Attempt Counter Reset
After commit 86e85af, spin attempt counters are properly reset when:
- Entering OBSTACLE_AVOID from forward states (FORWARD_1, FORWARD_2, FINISH_SPIN)
- Starting first spin check in OBSTACLE_AVOID state
- Calling reset service

### Memory Optimization
The code reuses `self.cloud_message` instead of creating new PointCloud2 objects each callback to reduce memory overhead.

### State Transitions
All state transitions happen in the main timer callback (`drive_callback`) with obstacle avoidance checks taking priority. The OBSTACLE_AVOID state overrides all movement commands and handles spinning logic internally.

## Related Project: simple_drive (LIDAR-based Obstacle Avoidance)

The `/home/ubuntu/ros2_ws/src/simple_drive` directory contains a LIDAR-based implementation for comparison with the depth camera version.

### Comparison: LIDAR vs Depth Camera

| Aspect | simple_drive (LIDAR) | depth_cam_drive (Depth Camera) |
|--------|----------------------|-------------------------------|
| **Sensor** | `sensor_msgs/LaserScan` from `/scan` topic | `sensor_msgs/PointCloud2` from `/depth_cam/depth/points` |
| **Data Format** | Array of ranges with pre-calculated angles | Raw byte buffer requiring struct unpacking |
| **Memory** | Message object reused naturally | Manual field parsing to avoid new objects |
| **Calibration** | No calibration needed (forward-facing LIDAR) | +0.4m offset for rear-mounted camera |
| **Polling Rate** | 20ms (50Hz) in simple_drive_node.py | 100ms (100Hz) for faster detection |

### Key Differences in Code

**LIDAR Parsing (simple_drive)**: Uses direct array access
```python
# Simple range array with pre-calculated angles
ranges = self.scan_message.ranges
for i, distance in enumerate(ranges):
    angle = angle_min + i * angle_increment
```

**Depth Camera Parsing (depth_cam_drive)**: Requires struct unpacking on raw bytes
```python
# Manual byte buffer parsing for PointCloud2
buf = bytearray(self.cloud_message.data)
x_bytes = struct.unpack('<f', buf[x_pos:x_pos+4])[0]
z_bytes = struct.unpack('<f', buf[z_pos:z_pos+4])[0]
```

### LIDAR Implementation Notes (from simple_drive)

- **Timer**: Runs at 50ms intervals (`timer_period = 0.05`) in `obstacle_avoidance_node.py`
- **State Machine**: Similar structure with WAIT, FORWARD_1, TURN_SPIN, FORWARD_2, FINISH_SPIN, DONE, OBSTACLE_AVOID states
- **Spin Logic**: Accumulates angle over time, checks for clear path every ~0.6s
- **Parameters**: Uses same parameter names and defaults (except `stop_distance = 0.5` vs `1.1`)

See `simple_drive/README` in the sibling directory for build/run instructions.

## Package Dependencies (package.xml)

- `rclpy`: ROS 2 Python client library
- `geometry_msgs`: For Twist messages (velocity commands)
- `sensor_msgs`: For PointCloud2 messages (depth data)
- `std_srvs`: For Trigger service type

Test dependencies: `ament_copyright`, `ament_flake8`, `ament_pep257`, `pytest`

## Setup Files

- `setup.py`: Python package definition with console script entry points
- `setup.cfg`: Python configuration (PEP8 style checks)
- `resource/depth_cam_drive`: ROS 2 resource for package indexing
