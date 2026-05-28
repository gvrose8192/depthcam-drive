#!/usr/bin/env python3
import sys
import struct
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
from sensor_msgs.msg import PointCloud2, PointField
import math


class DepthCamDriveNode(Node):
    def __init__(self):
        super().__init__('depth_cam_drive')

        # Parameters
        self.linear_speed = float(self.declare_parameter('linear_speed', 0.2).value)
        self.angular_speed = float(self.declare_parameter('angular_speed', 0.5).value)
        self.move_distance = float(self.declare_parameter('move_distance', 1.25).value)

        # Obstacle avoidance parameters with defaults for rear-mounted camera
        # stop_distance triggers when obstacle is this far away (calibrated distance)
        self.stop_distance = float(self.declare_parameter('stop_distance', 1.1).value)  # calibrated: obstacle triggers stop at this distance
        self.spin_speed = float(self.declare_parameter('spin_speed', 1.0).value)
        self.max_spin_attempts = int(self.declare_parameter('max_spin_attempts', 4).value)
        self.attempt_timeout = float(self.declare_parameter('attempt_timeout', 2.5).value)

        # Publisher
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        self.twist = Twist()

        # State machine variables
        self.state = 'WAIT'
        self.drive_duration = None
        self.action_start_time = None
        self.wait_timeout = 2.0

        # Depth camera point cloud subscription for obstacle avoidance (500ms polling)
        self.cloud_message = None
        self.subscription = self.create_subscription(
            PointCloud2,
            '/depth_cam/depth/points',  # Topic where depth camera publishes
            self.cloud_callback,
            10
        )

        # Clock and timer
        self.clock = self.get_clock()
        self.timer_period = 0.1  # 100ms polling for faster obstacle detection (increases CPU usage) (reduced memory overhead)
        self.timer = self.create_timer(self.timer_period, self.drive_callback)

        # Create services (MUST be instance methods to access self)
        self.reset_service = self.create_service(Trigger, '/depth_cam_drive/reset', self.handle_reset)
        self.start_service = self.create_service(Trigger, '/depth_cam_drive/start', self.handle_start)

        # Spin attempt tracking variables (initialized in handle_start for consistency)
        self.spin_attempt_num = 0
        self.spin_attempt_time = None

        self.get_logger().info(
            f"Depth Cam Drive Node initialized. "
            f"Linear speed: {self.linear_speed} m/s, Angular speed: {self.angular_speed} rad/s, "
            f"Move distance: {self.move_distance}m, Stop distance: {self.stop_distance}m, "
            f"Spin speed: {self.spin_speed} rad/s"
        )


    def handle_reset(self, request, response):
        """Handle reset service calls - MUST be at class level"""
        self.state = 'WAIT'
        self.action_start_time = None
        self.drive_duration = None

        # Clear any pending velocity commands
        self.twist.linear.x = 0.0
        self.twist.angular.z = 0.0
        self.publisher_.publish(self.twist)

        # Reset obstacle tracking (including spin attempt state)
        self.cloud_message = None
        self.spin_attempt_num = 0
        self.spin_attempt_time = None

        response.success = True
        response.message = "Robot reset successfully"
        return response

    def cloud_callback(self, msg):
        """Callback when new depth camera point cloud data is received."""
        if msg.width > 0 and getattr(msg, 'height', 0) > 0:
            self.cloud_message = msg
        else:
            self.get_logger().warning("Received PointCloud2 message but width or height is zero!")
            self.cloud_message = None

    def find_closest_obstacle(self):
        """Find closest obstacle in forward direction using point cloud.

        In ROS Camera Coordinate System: Z = depth/forward, X = left/right, Y = up/down
        Forward-facing obstacles have z > 0 (in front of camera)
        Uses depth camera's ability to detect closer obstacles more precisely.

        NOTE: Depth cameras may output in millimeters - check 'is_bigendian' or point format
              Some RGB-D sensors use float32 with mm scale, some use meters.
        """
        self.get_logger().info("DEBUG: find_closest_obstacle called - checking for obstacles")
        if self.cloud_message is None:
            return None

        # Parse PointCloud2 message fields to find offsets for x, y, z
        point_fields = {field.name: field.offset for field in self.cloud_message.fields}

        # Check we have required fields
        required = {'x', 'y', 'z'}
        if not all(f in point_fields for f in required):
            self.get_logger().warning("PointCloud2 missing x/y/z fields")
            return None

        x_offset = point_fields['x']
        y_offset = point_fields['y']
        z_offset = point_fields['z']

        # Get point_step and row_step for calculating positions
        point_step = getattr(self.cloud_message, 'point_step', 16)
        row_step = getattr(self.cloud_message, 'row_step', point_step)

        self.get_logger().debug(f"DEBUG: PointCloud2 meta - x_offset={x_offset}, y_offset={y_offset}, z_offset={z_offset}, "
                                f"point_step={point_step}, row_step={row_step}, width={self.cloud_message.width}, "
                                f"is_bigendian={getattr(self.cloud_message, 'is_bigendian', False)}, "
                                f"range_max={getattr(self.cloud_message, 'range_max', 'N/A')}")

        # Read raw buffer from ROS message
        buf = bytearray(self.cloud_message.data) if isinstance(self.cloud_message.data, bytes) else self.cloud_message.data

        closest_dist = float('inf')
        found_any = False
        total_points_read = 0
        is_bigendian = getattr(self.cloud_message, 'is_bigendian', False)

        num_points = self.cloud_message.width * self.cloud_message.height if hasattr(self.cloud_message, 'height') else self.cloud_message.width

        point_step = getattr(self.cloud_message, 'point_step', 16)

        for i in range(num_points):
            try:
                # Calculate positions for x, y, z fields of this point using point_step
                x_pos = x_offset + i * point_step if is_bigendian else x_offset + i * point_step
                y_pos = y_offset + i * point_step
                z_pos = z_offset + i * point_step

                # Read float32 values (common for depth cameras)
                x_bytes = struct.unpack('<f', buf[x_pos:x_pos+4])[0]
                y_bytes = struct.unpack('<f', buf[y_pos:y_pos+4])[0]
                z_bytes = struct.unpack('<f', buf[z_pos:z_pos+4])[0]

                # Skip invalid points (NaN, infinity, or negative values)
                if math.isnan(x_bytes) or math.isinf(x_bytes):
                    continue
                if math.isnan(z_bytes) or math.isinf(z_bytes):
                    continue

                total_points_read += 1

                # DEBUG: Log the first point we successfully read to verify parsing is correct
                if total_points_read == 1:
                    self.get_logger().info(
                        f"DEBUG: First point parsed - x={x_bytes:.2f}m, z_raw={z_bytes:.2f}m. "
                        f"After calibration offset (+0.4m), distance relative to front bumper = {z_calibrated:.2f}m."
                    )
                # Camera reads from its position at rear of vehicle, not front bumper
                # Offset ~0.4m adjusts distance to be relative to front bumper
                z_calibrated = z_bytes + 0.4

                # Use calibrated Z values for obstacle detection (in meters)
                if z_calibrated > 0.2 and abs(x_bytes) < 2.0:
                    dist = z_calibrated
                    if dist < closest_dist:
                        closest_dist = dist
                        found_any = True

            except Exception as e:
                continue

        if not found_any:
            num_points = self.cloud_message.width * getattr(self.cloud_message, 'height', 1) if hasattr(self.cloud_message, 'height') else self.cloud_message.width

            self.get_logger().info(
                f"DEBUG: No obstacles found. "
                f"Points analyzed: {total_points_read}/{num_points} total."
            )

            # Helpful troubleshooting for rear-mounted camera setup
            self.get_logger().info(
                "Troubleshooting tips:"
                "1) Check topic '/depth_cam/depth/points' exists (use 'ros2 topic info /depth_cam/depth/points')"
                "2) If calibration offset needs adjustment, modify the '+ 0.4' value in find_closest_obstacle()"
                "3) Make sure depth camera driver is publishing PointCloud2 messages"
            )
            return None

        # Obstacle detected - display calibrated distance from front bumper
        self.get_logger().info(
            f"DEBUG: Obstacle detected at {closest_dist:.2f}m from front bumper. "
            f"Calibrated point_step={point_step}, is_bigendian={is_bigendian}"
        )
        return closest_dist if closest_dist < 4.5 else None

    def handle_start(self, request, response):
        """Handle start service calls - immediately starts forward movement"""
        # Reset state machine and IMMEDIATELY transition to FORWARD_1
        self.state = 'FORWARD_1'
        self.action_start_time = self.clock.now().nanoseconds / 1e9
        self.drive_duration = None

        # Clear any pending velocity commands
        self.twist.linear.x = 0.0
        self.twist.angular.z = 0.0
        self.publisher_.publish(self.twist)

        # Reset obstacle avoidance tracking
        self.cloud_message = None
        self.spin_attempt_num = 0
        self.spin_attempt_time = None

        self.get_logger().info("Starting movement sequence")

        response.success = True
        response.message = "Starting movement sequence"
        return response

    def drive_callback(self):
        now = self.clock.now().nanoseconds / 1e9

        # Check for obstacle in moving states (FORWARD_1, TURN_SPIN, FORWARD_2, FINISH_SPIN)
        obstacle_distance = None
        if self.state in ['FORWARD_1', 'TURN_SPIN', 'FORWARD_2', 'FINISH_SPIN']:
            obstacle_distance = self.find_closest_obstacle()

        # Debug: log state and obstacle info
        if self.state == 'FORWARD_1':
            msg = "" if self.cloud_message is None else f"cloud_msg_received=True"
            self.get_logger().info(f"FORWARD_1: {msg}, obstacle={obstacle_distance}")

        # Wait state
        if self.state == 'WAIT':
            return

        elif self.state == 'FORWARD_1':
            # Obstacle avoidance - emergency stop if obstacle detected
            if obstacle_distance is not None and obstacle_distance <= self.stop_distance:
                self.state = 'OBSTACLE_AVOID'
                self.twist.linear.x = 0.0
                self.twist.angular.z = 0.0
                self.publisher_.publish(self.twist)
                # Reset spin attempt counter when entering OBSTACLE_AVOID from FORWARD_1
                self.spin_attempt_num = 0
                self.spin_attempt_time = None
            else:
                self.twist.linear.x = self.linear_speed
                self.twist.angular.z = 0.0
                self.publisher_.publish(self.twist)

                duration = self.move_distance / self.linear_speed
                if self.action_start_time is not None and (now - self.action_start_time >= duration):
                    self.state = 'TURN_SPIN'
                    self.action_start_time = now

        elif self.state == 'OBSTACLE_AVOID':
            obstacle_dist = self.find_closest_obstacle()

            angle_per_spin = math.pi / 4  # 45° per spin check (~0.8s at 1 rad/s)
            time_since_spin = now - self.spin_attempt_time if self.spin_attempt_time else 0

            # Check if we've spun at least 45° and should reset attempt counter for next check
            if self.spin_attempt_time is None or time_since_spin >= angle_per_spin * 0.9:
                # Reset spin attempt tracking for new 45° check cycle
                self.spin_attempt_num = 0
                self.spin_attempt_time = now

                # Check if obstacle has cleared enough to resume forward movement
                if obstacle_dist is not None and obstacle_dist > self.stop_distance:
                    self.get_logger().info(f"Path clear (obstacle dist={obstacle_dist:.2f}m), resuming FORWARD_1")
                    self.state = 'FORWARD_1'
                    self.action_start_time = now
                else:
                    # Obstacle still present, begin spin cycle
                    if self.spin_attempt_num <= self.max_spin_attempts:
                        self.spin_attempt_num += 1
                        self.get_logger().debug(f"Spin attempt {self.spin_attempt_num}/{self.max_spin_attempts} to check for clear path")
            elif obstacle_dist is not None and self.spin_attempt_num > 0:
                # In middle of spin cycle, increment if still blocked
                if obstacle_dist <= self.stop_distance:
                    self.spin_attempt_num += 1

            # Determine angular velocity for this iteration
            current_angular_vel = 0.0

            # Keep spinning if we haven't exceeded max attempts AND there's still an obstacle
            if obstacle_dist is not None and obstacle_dist <= self.stop_distance:
                if self.spin_attempt_num <= self.max_spin_attempts:
                    current_angular_vel = -self.spin_speed
            elif self.spin_attempt_time is None:
                # First time seeing obstacle, start spinning
                if self.spin_attempt_num <= self.max_spin_attempts:
                    current_angular_vel = -self.spin_speed

            # Apply zero linear velocity in OBSTACLE_AVOID state
            self.twist.linear.x = 0.0

            # After max attempts, transition to DONE state if still blocked
            if self.spin_attempt_num > self.max_spin_attempts:
                self.state = 'DONE'
                self.get_logger().info("Max spin attempts exceeded, giving up on obstacle avoidance")
            else:
                # Continue spinning if there's an obstacle we can't clear yet
                if obstacle_dist is not None and obstacle_dist <= self.stop_distance:
                    current_angular_vel = -self.spin_speed

                # If we've spun enough, start a fresh 45° check cycle
                if time_since_spin >= angle_per_spin * 0.9 and self.spin_attempt_num > 0:
                    self.spin_attempt_time = now
                    if obstacle_dist is not None and obstacle_dist > self.stop_distance:
                        self.state = 'FORWARD_1'
                        self.action_start_time = now

            self.twist.angular.z = current_angular_vel
            self.publisher_.publish(self.twist)

        elif self.state == 'TURN_SPIN':
            # Obstacle avoidance check
            if obstacle_distance is not None and obstacle_distance <= self.stop_distance:
                self.state = 'OBSTACLE_AVOID'
                self.twist.linear.x = 0.0
                self.twist.angular.z = 0.0
                self.publisher_.publish(self.twist)
                # Reset spin attempt counter when entering OBSTACLE_AVOID from TURN_SPIN
                self.spin_attempt_num = 0
                self.spin_attempt_time = None
            else:
                self.twist.linear.x = 0.0
                self.twist.angular.z = -self.angular_speed
                self.publisher_.publish(self.twist)

                angle_to_spin = math.pi  # 180° in radians
                spin_duration = angle_to_spin / self.angular_speed

                if self.action_start_time is not None and (now - self.action_start_time >= spin_duration):
                    self.state = 'FORWARD_2'
                    self.action_start_time = now

        elif self.state == 'FORWARD_2':
            # Obstacle avoidance check
            if obstacle_distance is not None and obstacle_distance <= self.stop_distance:
                self.state = 'OBSTACLE_AVOID'
                self.twist.linear.x = 0.0
                self.twist.angular.z = 0.0
                self.publisher_.publish(self.twist)
                # Reset spin attempt counter when entering OBSTACLE_AVOID from FORWARD_2
                self.spin_attempt_num = 0
                self.spin_attempt_time = None
            else:
                speed = self.linear_speed  # moving backward relative to original heading
                self.twist.linear.x = speed
                self.twist.angular.z = 0.0
                self.publisher_.publish(self.twist)

                duration = self.move_distance / abs(speed)
                if self.action_start_time is not None and (now - self.action_start_time >= duration):
                    self.state = 'FINISH_SPIN'
                    self.action_start_time = now

        elif self.state == 'FINISH_SPIN':
            # Obstacle avoidance check
            if obstacle_distance is not None and obstacle_distance <= self.stop_distance:
                self.state = 'OBSTACLE_AVOID'
                self.twist.linear.x = 0.0
                self.twist.angular.z = 0.0
                self.publisher_.publish(self.twist)
                # Reset spin attempt counter when entering OBSTACLE_AVOID from FINISH_SPIN
                self.spin_attempt_num = 0
                self.spin_attempt_time = None
            else:
                self.twist.linear.x = 0.0
                self.twist.angular.z = -self.angular_speed  # Right turn for 180°
                self.publisher_.publish(self.twist)

                angle_to_spin = math.pi  # 180° in radians
                spin_duration = angle_to_spin / self.angular_speed

                if self.action_start_time is not None and (now - self.action_start_time >= spin_duration):
                    self.state = 'DONE'
                    self.action_start_time = now

        elif self.state == 'DONE':
            # Keep publishing stopped velocity in DONE state
            self.twist.linear.x = 0.0
            self.twist.angular.z = 0.0
            self.publisher_.publish(self.twist)

    def set_duration(self, state_name, duration):
        """Helper to set how long the robot should move in seconds"""
        self.drive_duration = duration
        self.action_start_time = self.clock.now().nanoseconds / 1e9

    def stop_and_wait(self):
        """Stop and wait - always publishes zero velocity"""
        self.twist.linear.x = 0.0
        self.twist.angular.z = 0.0
        self.publisher_.publish(self.twist)

    def move_forward(self, speed=None):
        """Helper to move forward - respects OBSTACLE_AVOID state"""
        if speed is None:
            speed = self.linear_speed

        # Always check obstacle avoidance first
        if self.state == 'OBSTACLE_AVOID':
            return True

        self.twist.linear.x = speed
        self.twist.angular.z = 0.0
        duration = self.move_distance / speed
        now = self.clock.now().nanoseconds / 1e9

        if self.action_start_time is not None and (now - self.action_start_time >= duration):
            self.state = 'TURN_SPIN'
            self.action_start_time = now
            return False
        self.publisher_.publish(self.twist)
        return True

    def spin_robot(self):
        """Helper to spin robot - respects OBSTACLE_AVOID state"""
        speed = self.angular_speed

        # Always check obstacle avoidance first
        if self.state == 'OBSTACLE_AVOID':
            return True

        self.twist.linear.x = 0.0
        self.twist.angular.z = speed
        angle_to_spin = math.pi
        spin_duration = angle_to_spin / speed

        if self.state == 'TURN_SPIN':
            now = self.clock.now().nanoseconds / 1e9
            if self.action_start_time is not None and (now - self.action_start_time >= spin_duration):
                self.state = 'FORWARD_2'
                self.action_start_time = now
                return False

        self.publisher_.publish(self.twist)
        return True

    def stop_drive_and_exit(self):
        """Stop the robot - respects OBSTACLE_AVOID state"""
        if self.state == 'OBSTACLE_AVOID':
            pass  # Already stopped by obstacle avoidance
        else:
            self.twist.linear.x = 0.0
            self.twist.angular.z = 0.0
            self.publisher_.publish(self.twist)

    def spin_finish(self):
        """Spin for finish - respects OBSTACLE_AVOID state"""
        if self.state == 'OBSTACLE_AVOID':
            return True

        speed = self.angular_speed
        self.twist.linear.x = 0.0
        self.twist.angular.z = speed
        self.publisher_.publish(self.twist)
        return True

def main(args=None):
    rclpy.init()
    node = DepthCamDriveNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

