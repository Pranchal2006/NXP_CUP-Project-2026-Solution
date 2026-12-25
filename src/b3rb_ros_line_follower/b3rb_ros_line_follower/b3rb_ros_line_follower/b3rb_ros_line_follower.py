# Copyright 2024-2026 NXP
# Copyright 2016 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
import rclpy
from rclpy.node import Node
import math
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import String
from synapse_msgs.msg import EdgeVectors, ServerCommunication

QOS_PROFILE_DEFAULT = 10
PI = math.pi

# Control bounds
SPEED_MIN = 0.0
SPEED_MAX = 5.0
TURN_MIN = -1.25
TURN_MAX = 1.25

# ------------------ Mapping Dictionaries ------------------

# 1. Converts sanitized (uppercased) QR code payload strings to building sign letters.
#    Handles both underscore and space variants emitted by different QR encoders.
QR_TO_LETTER_MAP = {
    "PATIENT_1": "A", "HOSPITAL_1": "X",
    "PATIENT_2": "B", "HOSPITAL_2": "Y",
    "PATIENT_3": "C", "HOSPITAL_3": "Z",
    "PATIENT 1": "A", "HOSPITAL 1": "X",
    "PATIENT 2": "B", "HOSPITAL 2": "Y",
    "PATIENT 3": "C", "HOSPITAL 3": "Z",
}

# 2. Sequential destination map for testing without active municipal server
NEXT_DESTINATION_MAP = {
    "A": "X",  # From Patient 1 (A), navigate to Hospital 1 (X)
    "X": "B",  # From Hospital 1 (X), navigate to Patient 2 (B)
    "B": "Y",  # From Patient 2 (B), navigate to Hospital 2 (Y)
    "Y": "C",  # From Hospital 2 (Y), navigate to Patient 3 (C)
    "C": "Z"   # From Patient 3 (C), navigate to Hospital 3 (Z)
}

# ------------------ Lane-Following Parameters ------------------

# Estimated lane half-width in pixels for virtual center inference (single-vector frames)
ESTIMATED_LANE_HALF_WIDTH_PX = 180.0

# Driving Speed Constants
NORMAL_SPEED = 2.2          # Forward speed for lane following
AVOIDANCE_SPEED = 0.12       # Forward speed during smooth arc obstacle avoidance
JUNCTION_SPEED = 0.7        # Slow constant speed during junction to prevent going out of bounds

# Steering Constants (Junction)
JUNCTION_STEER_LEFT = 3.0    # Maximum left turn authority for full 90-degree sweep
JUNCTION_STEER_RIGHT = -3.0  # Maximum right turn authority for full 90-degree sweep
JUNCTION_STEER_STRAIGHT = 0.0# Straight maneuver at junction

# 3-Phase Junction Timing (Frames - Approx 10 frames = 1 second)
JUNCTION_CENTERING_FRAMES = 45  # Phase 0: drive straight to centre on junction before turning (12 frames to settle onto correct lane)
MIN_JUNCTION_HOLD_FRAMES = 30   # Phase 1: unconditional blind-turn duration (full 90° sweep)
MAX_JUNCTION_TIMEOUT_FRAMES = 10 # Phase 2: hard timeout if new lane line not detected

# Smooth Arc Obstacle Avoidance Parameters
# Dynamic steer = dodge_direction * clamp(ARC_STEER_GAIN / center_min_dist, ARC_STEER_MIN, ARC_STEER_MAX)
ARC_STEER_GAIN = 1.2         # Proportional gain: larger = tighter arc at close range
ARC_STEER_MIN = 0.25         # Minimum arc steering magnitude (prevent negligible correction)
ARC_STEER_MAX = 0.55         # Maximum arc steering magnitude (prevent over-correction)
SAFETY_DISTANCE = 0.65       # Obstacle trigger distance (meters): begin avoidance arc
CLEARANCE_DISTANCE = 0.65    # Minimum front clearance to exit avoidance arc (meters)

# ------------------ Curvature-Based Cornering Speed ------------------
# speed = base_speed * max(MIN_CORNER_SPEED_FRACTION, 1.0 - CORNER_SPEED_GAIN * |turn|/TURN_MAX)
# Replaces the old near-flat 80%-flat / cube-root-cosine formulas, which barely reduced
# speed on sharp curves and made the buggy run wide/off-track at higher NORMAL_SPEED.
CORNER_SPEED_GAIN = 1.5             # How aggressively speed drops as steering magnitude increases
                                    # (raised from 0.75 → 1.5 to compensate for NORMAL_SPEED 1.1→2.2:
                                    #  gentle curve turn≈0.3 now gives speed_scale≈0.64 instead of 0.82)
MIN_CORNER_SPEED_FRACTION = 0.25    # Floor so it never stalls fully mid-curve (lowered from 0.30→0.25)

# State Machine Definitions
STATE_LANE_FOLLOWING     = "LANE_FOLLOWING"
STATE_AVOIDING           = "AVOIDING"
STATE_JUNCTION_TURN      = "JUNCTION_TURN"
STATE_WAITING_FOR_SERVER = "WAITING_FOR_SERVER"  # Buggy halted at patient/hospital, waiting for server
STATE_PARKING            = "PARKING"

# Proximity Guard Constants
PROX_THRESHOLD = 0.55
PROX_GAIN = 3.5

# ------------------ Forward Nose-In Parking Parameters ------------------
TEST_PARK_AT_Y = False

# Phase 0: Search & Align Forward
PARK_SEARCH_SPEED = 0.45       
PARK_SLOT_OPEN_DIST = 1.2      
PARK_ALIGN_TIME = 0.5         

# Phase 1: Forward Swing into Bay
PARK_SWING_SPEED = 0.45        
PARK_SWING_STEER = 1.2         
PARK_SWING_TIME = 2.0          

# Phase 2: Pull Straight In
PARK_STRAIGHT_SPEED = 0.35     
PARK_STRAIGHT_TIME = 2.0       


class LineFollower(Node):
    """
    Advanced Control Node for B3RB Buggy.
    """

    def __init__(self):
        super().__init__('line_follower')

        # ------------------ Subscriptions ------------------

        # 1. Lane Edge Vectors
        self.subscription_vectors = self.create_subscription(
            EdgeVectors,
            '/edge_vectors',
            self.edge_vectors_callback,
            QOS_PROFILE_DEFAULT)

        # 2. LIDAR Scanner
        self.subscription_lidar = self.create_subscription(
            LaserScan,
            '/scan',
            self.lidar_callback,
            QOS_PROFILE_DEFAULT)

        # 3. Server Communication
        self.subscription_server = self.create_subscription(
            ServerCommunication,
            '/ServerCommunication',
            self.server_communication_callback,
            QOS_PROFILE_DEFAULT)

        # 4. QR Code Detections
        self.subscription_qr = self.create_subscription(
            String,
            '/qr_detection',
            self.qr_detection_callback,
            QOS_PROFILE_DEFAULT)

        # 5. Sign Board Detections
        self.subscription_signs = self.create_subscription(
            String,
            '/sign_board_detection',
            self.sign_board_callback,
            QOS_PROFILE_DEFAULT)

        # ------------------ Publishers ------------------

        self.publisher_joy = self.create_publisher(
            Joy,
            '/cerebri/in/joy',
            QOS_PROFILE_DEFAULT)

        self.publisher_server = self.create_publisher(
            ServerCommunication,
            '/ServerCommunication',
            QOS_PROFILE_DEFAULT)

        # Publishes QR content (once per location) and final "PARKED" string
        self.publisher_status = self.create_publisher(
            String,
            '/mission_status',
            QOS_PROFILE_DEFAULT)

        # ------------------ Control & State Variables ------------------

        self.target_speed = NORMAL_SPEED
        self.target_turn = 0.0

        # Calculated lane controls (written by edge_vectors_callback, read by publish_drive_commands)
        self.lane_speed = NORMAL_SPEED
        self.lane_turn = 0.0
        self.prevSpeed = NORMAL_SPEED
        self.prevTurn = 0.0
        self.current_vector_count = 2

        # Frame counters for vision-based timing (robust against laptop lag)
        self.vision_frame_count = 0
        self.post_turn_centering_frame = -999  # Post-Turn Centering Boost Window
        self.signboard_ignore_until_frame = 0  # Cooldown frames for ignoring signboards
        self.junction_start_frame = 0          # Frame when junction turn started

        # Persistent State Machine
        self.system_clock_time = 0.0        # Synthetic clock driven by camera frames (scales with system performance)
        self.state = STATE_LANE_FOLLOWING
        self.state_start_time = self.system_clock_time
        self.dodge_direction = 1.0  # +1.0 = steer Left, -1.0 = steer Right

        # Smooth arc avoidance: continuous steer computed from LiDAR each cycle
        self.arc_steer = 0.0

        # Vector-Loss Junction Navigation Variables
        self.latched_junction_turn = None    # Latched direction string: "Left", "Right", "Straight"
        self.latched_junction_steer = 0.0   # Corresponding numeric steer magnitude
        self.junction_steer = 0.0
        self.junction_direction = "Straight"
        self.zero_vector_frames = 0         # Debounce counter for false vector-loss events
        self.valid_tracking_frames = 0      # Counts consecutive frames where lane is successfully tracked
        self.has_established_lane = True    # True if lane tracking is confident, preventing back-to-back false junctions

        # Minimum Zone Distance Readings from LiDAR (updated each lidar_callback cycle)
        self.center_min_dist = float('inf')
        self.left_min_dist = float('inf')
        self.right_min_dist = float('inf')
        self.side_left_min_dist = float('inf')
        self.side_right_min_dist = float('inf')

        # Sequential Destination Mapping
        self.current_destination = "A"  # Initial target letter: Patient 1 ("A")
        self.mission_completed = False

        # Server Communication State (used for arrival handshake with municipal_server node)
        self.uid_counter         = 10     # Monotonically increasing UID for every server message
        self.server_ack_received = False  # True once server sends immediate ACK (ack=1)
        self.server_ack_time     = 0.0   # system_clock_time when ACK was received (Phase-2 timer)
        self.server_request_time = 0.0   # system_clock_time of last sent request (for retry)
        self.server_retry_count  = 0     # Number of retransmissions attempted so far
        self.pending_location    = None  # Location letter currently being reported to server
        self.hospitals_delivered = 0     # Count of hospitals successfully delivered to (0-3)

        # Variables for Stop-After-QR-Passes logic
        self.target_qr_detected  = False
        self.qr_frames_passed = 0
        self.building_frames_passed = -1
        self.pending_raw_payload = None

        # --- ADJUSTABLE HARDWARE DELAY FOR QR STOPPING (FRAME BASED) ---
        self.stopping_frame_delay = 150  # Number of camera frames to wait before stopping

        # Parking State Variables
        self.park_search_dir = 1.0
        self.parking_side = None
        self.parking_start_time = 0.0
        self.parking_phase = 0
        self.park_slot_state = 0
        self.cone_start_time = 0.0
        self.gap_start_time = 0.0
        self.horizontal_left_dist = float('inf')
        self.horizontal_right_dist = float('inf')
        self.rear_left_min_dist = float('inf')
        self.rear_right_min_dist = float('inf')

        # Timer to publish drive commands at 10Hz
        self.control_timer = self.create_timer(0.1, self.publish_drive_commands)

        self.get_logger().info(
            f"Line Follower initialized. "
            f"Virtual Center ON ({ESTIMATED_LANE_HALF_WIDTH_PX}px). "
            f"Junction frames: speed={JUNCTION_SPEED}, steer=±{JUNCTION_STEER_LEFT}, "
            f"hold={MIN_JUNCTION_HOLD_FRAMES} frames, timeout={MAX_JUNCTION_TIMEOUT_FRAMES} frames. "
            f"Initial Destination: '{self.current_destination}'"
        )

    # ------------------ Core Control & Timer Callbacks ------------------

    def publish_drive_commands(self):
        """
        Timer callback running at 10Hz.
        Reads state machine output and publishes Joy message.
        """
        self.system_clock_time += 0.1  # Advance synthetic clock by 0.1s (10Hz). Automatically slows down on laggy systems.
        self.update_control_outputs()

        msg = Joy()
        msg.buttons = [1, 0, 0, 0, 0, 0, 0, 1]  # Manual override mode pattern
        msg.axes = [0.0, float(self.target_speed), 0.0, float(self.target_turn)]
        self.publisher_joy.publish(msg)

    def update_control_outputs(self):
        """
        Control Multiplexer — selects actuation values based on current state:
        """

        # --- TRIGGER STOP (QR + BUILDING DETECT MIN CONDITION) ---
        if self.target_qr_detected and self.state != STATE_WAITING_FOR_SERVER:
            self.qr_frames_passed += 1

            # Look for a building on the immediate left or right (distance < 1.5m)
            if self.building_frames_passed == -1:
                if self.side_left_min_dist < 1.5 or self.side_right_min_dist < 1.5:
                    self.building_frames_passed = 0
                    self.get_logger().info(f"[BUILDING DETECT] Building spotted! Stopping in 27 frames.")
            else:
                self.building_frames_passed += 1

            stop_condition = False

            # Condition 1: fallback threshold in frames
            if self.qr_frames_passed >= self.stopping_frame_delay:
                stop_condition = True

            # Condition 2: 25 frames have passed since building was spotted
            if self.building_frames_passed >= 22:
                stop_condition = True

            if stop_condition:
                self.get_logger().warn(
                    f"[DESTINATION ARRIVAL] Arrived at '{self.pending_raw_payload}' (Building '{self.pending_location}'). "
                    f"Halting buggy and notifying Municipal Server..."
                )

                # Halt buggy and enter server communication state
                self.latched_junction_turn = None
                self.latched_junction_steer = 0.0
                self.server_ack_received = False
                self.server_retry_count = 0
                self.state = STATE_WAITING_FOR_SERVER
                self.target_qr_detected = False  # Reset flag
                self.qr_frames_passed = 0
                self.building_frames_passed = -1

                # Fire first arrival packet to server
                self._send_server_request()

                # Immediately override commands to 0 to ensure the vehicle stops
                self.target_speed = 0.0
                self.target_turn = 0.0
                return
        # -------------------------------------------------------------

        if self.state == STATE_LANE_FOLLOWING:
            self.target_speed = self.lane_speed
            self.target_turn = self.lane_turn

        elif self.state == STATE_AVOIDING:
            self.target_speed = AVOIDANCE_SPEED
            self.target_turn = self.arc_steer   # Smooth arc: updated live by lidar_callback

        elif self.state == STATE_JUNCTION_TURN:
            self.target_speed = JUNCTION_SPEED

            if self.junction_steer == 0.0:
                self.target_turn = 0.0
            else:
                raw = self.junction_steer + 0.4 * self.lane_turn
                if self.junction_steer > 0:
                    self.target_turn = max(0.0, min(TURN_MAX, raw))
                else:
                    self.target_turn = min(0.0, max(TURN_MIN, raw))

        elif self.state == STATE_WAITING_FOR_SERVER:
            # Halt the buggy completely while waiting for server assignment
            self.target_speed = 0.0
            self.target_turn  = 0.0
            self._server_retry_check()   # Retransmit if server hasn't ACK'd yet

        elif self.state == STATE_PARKING:
            elapsed = self.system_clock_time - self.parking_start_time
            current_time = self.system_clock_time

            if self.parking_phase == 0:
                # Phase 0: Forward Sweep & Gap Detection
                self.target_speed = PARK_SEARCH_SPEED
                self.target_turn = self.lane_turn if self.current_vector_count > 0 else 0.0
                
                if self.parking_side is None:
                    if self.horizontal_left_dist < 1.2:
                        self.parking_side = "Left"
                    elif self.horizontal_right_dist < 1.2:
                        self.parking_side = "Right"

                side_dist = self.horizontal_left_dist if self.parking_side == "Left" else self.horizontal_right_dist

                if self.park_slot_state == 0:
                    if side_dist < 1.0:
                        self.park_slot_state = 1
                        self.get_logger().info(f"[PARKING] First cone detected on {self.parking_side}.")
                elif self.park_slot_state == 1:
                    if side_dist > 1.2:
                        self.park_slot_state = 2
                        self.get_logger().info(f"[PARKING] Passed first cone. Gap detected.")
                elif self.park_slot_state == 2:
                    if side_dist < 1.0:
                        self.park_slot_state = 3
                        self.get_logger().info(f"[PARKING] Second cone detected. Target gap found!")
                elif self.park_slot_state == 3:
                    if side_dist > 1.2:
                        self.park_slot_state = 4
                        self.gap_start_time = current_time
                        self.get_logger().info(f"[PARKING] Entering target gap. Aligning front...")
                elif self.park_slot_state == 4:
                    if current_time - self.gap_start_time >= PARK_ALIGN_TIME:
                        self.parking_phase = 1
                        self.parking_start_time = current_time
                        self.get_logger().info(f"[PARKING] Front aligned. Steering into bay.")

            elif self.parking_phase == 1:
                # Phase 1: Forward Turn into Bay
                self.target_speed = PARK_SWING_SPEED
                self.target_turn = PARK_SWING_STEER if self.parking_side == "Left" else -PARK_SWING_STEER
                
                # Stop turning when we face the end of the bay (center LiDAR drops) or time runs out
                if self.center_min_dist < 1.2 or elapsed > PARK_SWING_TIME:
                    self.parking_phase = 2
                    self.parking_start_time = current_time
                    self.get_logger().info("[PARKING] Turn complete. Pulling straight in.")

            elif self.parking_phase == 2:
                # Phase 2: Pull forward until close to the barrier
                self.target_speed = PARK_STRAIGHT_SPEED
                self.target_turn = 0.0
                
                if self.center_min_dist < 0.40 or elapsed > PARK_STRAIGHT_TIME:
                    self.parking_phase = 3
                    self.get_logger().info("[PARKING] Target depth reached.")

            elif self.parking_phase == 3:
                # Phase 3: Stop and broadcast
                self.target_speed = 0.0
                self.target_turn = 0.0
                if not self.mission_completed:
                    self.mission_completed = True
                    parked_msg = String()
                    parked_msg.data = "PARKED"
                    self.publisher_status.publish(parked_msg)
                    self.send_server_update("PARKED")
                    self.get_logger().warn("[MISSION COMPLETE] Parked successfully. Server notified.")

    def rover_move_manual_mode(self, speed, turn):
        """Helper to clamp and directly publish drive commands."""
        speed = float(max(min(speed, SPEED_MAX), -SPEED_MAX))
        turn = float(max(min(turn, TURN_MAX), -TURN_MAX))
        msg = Joy()
        msg.buttons = [1, 0, 0, 0, 0, 0, 0, 1]
        msg.axes = [0.0, speed, 0.0, turn]
        self.publisher_joy.publish(msg)

    # ------------------ Callback 1: Lane Following & Junction Entry ------------------

    def edge_vectors_callback(self, message):
        """
        Adaptive PD lane-following
        """
        self.vision_frame_count += 1
        current_time = self.system_clock_time

        if self.target_qr_detected and self.state != STATE_WAITING_FOR_SERVER:
            self.qr_frames_passed += 1

        self.current_vector_count = message.vector_count

        is_post_turn_boost = (self.vision_frame_count - self.post_turn_centering_frame < 10)
        base_speed = 0.35 if is_post_turn_boost else NORMAL_SPEED
        kP_base = 1.4 if is_post_turn_boost else 0.65
        kD_base = 0.35

        p_turn = 0.0
        vectors = message
        half_width = vectors.image_width / 2.0 if vectors.image_width > 0 else 1.0

        left_ratio = None
        right_ratio = None

        if vectors.vector_count == 0:
            self.valid_tracking_frames = 0
            self.lane_turn *= 0.8
            self.lane_speed = base_speed * 0.7
            self.zero_vector_frames += 1

            if self.state == STATE_LANE_FOLLOWING and self.latched_junction_turn is not None:
                if self.zero_vector_frames >= 2 and self.has_established_lane:
                    self.state = STATE_JUNCTION_TURN
                    self.state_start_time = current_time
                    self.junction_start_frame = self.vision_frame_count
                    self.junction_steer = self.latched_junction_steer
                    self.junction_direction = self.latched_junction_turn
                    self.zero_vector_frames = 0
                    self.get_logger().warn(
                        f"[JUNCTION ENTRY] Open junction confirmed (0 vectors x2 frames)! "
                        f"Executing '{self.junction_direction}' turn "
                        f"(steer={self.junction_steer}) at speed={JUNCTION_SPEED}. "
                        f"Phase 1 locked for {MIN_JUNCTION_HOLD_FRAMES} frames."
                    )
            return

        elif vectors.vector_count == 1:
            self.zero_vector_frames = 0
            self.valid_tracking_frames += 1
            if self.valid_tracking_frames >= 20:
                self.has_established_lane = True
            vec_x = (vectors.vector_1[0].x + vectors.vector_1[1].x) / 2.0

            if vec_x < half_width:
                virtual_center = vec_x + ESTIMATED_LANE_HALF_WIDTH_PX
            else:
                virtual_center = vec_x - ESTIMATED_LANE_HALF_WIDTH_PX

            deviation = half_width - virtual_center
            p_turn = deviation / half_width

        elif vectors.vector_count == 2:
            self.zero_vector_frames = 0
            self.valid_tracking_frames += 1
            if self.valid_tracking_frames >= 5:
                self.has_established_lane = True
            near_lx = vectors.vector_1[1].x
            near_rx = vectors.vector_2[1].x

            middle_x = (near_lx + near_rx) / 2.0
            deviation = half_width - middle_x
            p_turn = deviation / half_width

            left_ratio = near_lx / half_width
            right_ratio = (vectors.image_width - near_rx) / half_width

        deviation_magnitude = abs(p_turn)
        kP = kP_base * (0.9 + deviation_magnitude)
        kD = kD_base * (0.5 + deviation_magnitude)
        derivative_turn = p_turn - self.prevTurn

        turn = kP * p_turn + kD * derivative_turn
        turn = max(TURN_MIN, min(TURN_MAX, turn))

        turn_magnitude = min(1.0, abs(turn) / TURN_MAX)
        speed_scale = max(MIN_CORNER_SPEED_FRACTION, 1.0 - CORNER_SPEED_GAIN * turn_magnitude)
        speed = base_speed * speed_scale

        if left_ratio is not None and right_ratio is not None:
            left_overshoot = max(0.0, left_ratio - PROX_THRESHOLD)
            right_overshoot = max(0.0, right_ratio - PROX_THRESHOLD)
            net_correction = PROX_GAIN * (left_overshoot - right_overshoot)
            turn = max(TURN_MIN, min(TURN_MAX, turn + net_correction))

            if left_overshoot > 0 or right_overshoot > 0:
                speed = min(speed, base_speed * 0.5)

        if self.prevSpeed < 0.925 * base_speed and speed > 0.54 * base_speed:
            speed = 0.997 * self.prevSpeed + 0.003 * speed

        self.prevSpeed = speed
        self.prevTurn = turn
        self.lane_speed = speed
        self.lane_turn = turn

    # ------------------ Callback 2: LiDAR → Arc Avoidance State Machine ------------------

    def lidar_callback(self, message):
        """
        Parses 360° LaserScan into 3 front zones:
        """
        num_readings = len(message.ranges)
        if num_readings == 0:
            return

        angle_min = message.angle_min
        angle_inc = message.angle_increment
        range_min = message.range_min if message.range_min > 0.05 else 0.05
        range_max = message.range_max

        left_ranges = []
        center_ranges = []
        right_ranges = []
        side_left_ranges = []
        side_right_ranges = []

        # Parking Extra Zones
        horizontal_left_ranges = []
        horizontal_right_ranges = []

        for i, r in enumerate(message.ranges):
            if not math.isfinite(r) or r < range_min or r > range_max:
                continue

            angle = angle_min + i * angle_inc
            # Normalize angle to [-π, +π]
            while angle > math.pi:
                angle -= 2.0 * math.pi
            while angle < -math.pi:
                angle += 2.0 * math.pi

            if -0.25 <= angle <= 0.25:   # Center-Front (±14°)
                center_ranges.append(r)
            if 0.17 <= angle <= 0.78:    # Left-Front (+10° to +45°)
                left_ranges.append(r)
            if -0.78 <= angle <= -0.17:  # Right-Front (-45° to -10°)
                right_ranges.append(r)
            if 1.0 <= angle <= 2.2:      # Side-Left (+57° to +126°)
                side_left_ranges.append(r)
            if -2.2 <= angle <= -1.0:    # Side-Right (-126° to -57°)
                side_right_ranges.append(r)

            # --- PARKING ZONES ---
            if 1.48 <= angle <= 1.66:    # Horizontal-Left (+85° to +95°)
                horizontal_left_ranges.append(r)
            if -1.66 <= angle <= -1.48:  # Horizontal-Right (-95° to -85°)
                horizontal_right_ranges.append(r)

        self.center_min_dist = min(center_ranges) if center_ranges else float('inf')
        self.left_min_dist = min(left_ranges) if left_ranges else float('inf')
        self.right_min_dist = min(right_ranges) if right_ranges else float('inf')
        self.side_left_min_dist = min(side_left_ranges) if side_left_ranges else float('inf')
        self.side_right_min_dist = min(side_right_ranges) if side_right_ranges else float('inf')

        self.horizontal_left_dist = min(horizontal_left_ranges) if horizontal_left_ranges else float('inf')
        self.horizontal_right_dist = min(horizontal_right_ranges) if horizontal_right_ranges else float('inf')

        self.evaluate_arc_avoidance()

    def evaluate_arc_avoidance(self):
        """
        Smooth Arc Obstacle Avoidance State Machine.
        """
        current_time = self.system_clock_time

        if self.state in (STATE_JUNCTION_TURN, STATE_PARKING):
            if self.state == STATE_JUNCTION_TURN:
                self.evaluate_junction_exit(current_time)
            return

        if self.state == STATE_LANE_FOLLOWING:
            if self.center_min_dist < SAFETY_DISTANCE:
                self.state = STATE_AVOIDING
                self.state_start_time = current_time

                if self.left_min_dist >= self.right_min_dist:
                    self.dodge_direction = 1.0
                else:
                    self.dodge_direction = -1.0

        elif self.state == STATE_AVOIDING:
            if self.dodge_direction > 0 and self.left_min_dist < SAFETY_DISTANCE:
                self.dodge_direction = -1.0
            elif self.dodge_direction < 0 and self.right_min_dist < SAFETY_DISTANCE:
                self.dodge_direction = 1.0

            if self.center_min_dist > 0 and math.isfinite(self.center_min_dist):
                raw_steer = ARC_STEER_GAIN / self.center_min_dist
            else:
                raw_steer = ARC_STEER_MAX

            clamped_steer = max(ARC_STEER_MIN, min(ARC_STEER_MAX, raw_steer))
            self.arc_steer = self.dodge_direction * clamped_steer

            if self.center_min_dist > CLEARANCE_DISTANCE:
                self.arc_steer = 0.0
                self.state = STATE_LANE_FOLLOWING

    def evaluate_junction_exit(self, current_time):
        """
        3-Phase junction exit logic for STATE_JUNCTION_TURN (Frame-Based)
        """
        elapsed_frames = self.vision_frame_count - self.junction_start_frame

        if elapsed_frames < JUNCTION_CENTERING_FRAMES:
            self.junction_steer = 0.0
            return

        if self.junction_steer == 0.0 and self.latched_junction_steer != 0.0:
            self.junction_steer = self.latched_junction_steer

        turn_elapsed_frames = elapsed_frames - JUNCTION_CENTERING_FRAMES

        if turn_elapsed_frames < MIN_JUNCTION_HOLD_FRAMES:
            return

        hard_timeout_frames = JUNCTION_CENTERING_FRAMES + MAX_JUNCTION_TIMEOUT_FRAMES
        if self.current_vector_count >= 1 or elapsed_frames >= hard_timeout_frames:
            self.latched_junction_turn = None
            self.latched_junction_steer = 0.0
            self.post_turn_centering_frame = self.vision_frame_count
            self.signboard_ignore_until_frame = self.vision_frame_count + 60
            self.state = STATE_LANE_FOLLOWING
            self.has_established_lane = False
            self.valid_tracking_frames = 0

    # ------------------ Callback 3: Signboard Latching ------------------

    def sign_board_callback(self, message):
        """
        Parses "LETTER:DIRECTION" signboard detections (e.g. "A:Left").
        """
        if self.vision_frame_count < self.signboard_ignore_until_frame:
            return

        raw_data = message.data.strip()

        if ":" not in raw_data:
            return

        try:
            letter, direction = raw_data.split(":", 1)
            letter = letter.strip().upper()
            direction = direction.strip()

            if letter == self.current_destination.strip().upper():
                if self.latched_junction_turn != direction:
                    self.latched_junction_turn = direction

                    if direction.lower() == "left":
                        self.latched_junction_steer = JUNCTION_STEER_LEFT
                    elif direction.lower() == "right":
                        self.latched_junction_steer = JUNCTION_STEER_RIGHT
                    else:
                        self.latched_junction_steer = JUNCTION_STEER_STRAIGHT

        except Exception as e:
            self.get_logger().error(f"Failed to parse signboard '{raw_data}': {e}")

    # ------------------ Callback 4: QR Code Arrival ------------------

    def qr_detection_callback(self, message):
        """
        Handles QR code scans on /qr_detection.
        """
        # Ironclad QR Lockout - ignore all QRs if parking or waiting for server, or if mission complete
        if self.hospitals_delivered >= 3 or self.state in (STATE_WAITING_FOR_SERVER, STATE_PARKING):
            return

        raw_payload = message.data.strip()
        if not raw_payload:
            return

        clean_text = (
            raw_payload
            .replace("{", "")
            .replace("}", "")
            .replace("LOC:", "")
            .strip()
            .upper()
        )

        scanned_letter = QR_TO_LETTER_MAP.get(clean_text, clean_text)

        if scanned_letter != self.current_destination:
            return

        if not self.target_qr_detected:
            if TEST_PARK_AT_Y:
                is_last_hospital = (scanned_letter == "Y")
            else:
                is_last_hospital = (self.hospitals_delivered == 2 and scanned_letter in ("X", "Y", "Z"))
            
            if is_last_hospital:
                self.get_logger().warn(f"[QR IN VIEW] Final Target '{scanned_letter}' detected. Fast-tracking to parking search!")
                msg = String()
                msg.data = f"ARRIVED_{self.current_destination}"
                self.publisher_status.publish(msg)
                
                self.state = STATE_PARKING
                self.park_search_dir = 1.0  
                self.parking_side = None
                self.park_slot_state = 0
                self.parking_phase = 0
                self.parking_start_time = self.system_clock_time
                self.gap_start_time = 0.0
            else:
                self.get_logger().info(f"[QR IN VIEW] Target '{scanned_letter}' detected.")
                self.target_qr_detected = True
                self.qr_frames_passed = 0
                self.pending_location = scanned_letter
                self.pending_raw_payload = raw_payload

    # ------------------ Server Communication Callback ------------------

    def server_communication_callback(self, message):
        """
        Handles incoming server messages on /ServerCommunication.
        """
        if message.dest != 1 or message.src == 1:
            return

        if self.state not in (STATE_WAITING_FOR_SERVER, STATE_PARKING):
            return  
        
        if self.state == STATE_PARKING and message.msg.strip().upper() not in ("PARKED", "OK"):
            return 

        if message.ack == 1:
            self.server_ack_received = True
            return

        if message.ack == 0 and message.msg.strip():
            assigned_dest = message.msg.strip().upper()

            ack_reply = ServerCommunication()
            ack_reply.src = 1
            ack_reply.dest = 2
            ack_reply.uid = message.uid
            ack_reply.ack = 1
            ack_reply.msg = ""
            self.publisher_server.publish(ack_reply)

            if assigned_dest in ("A", "B", "C"):
                self.hospitals_delivered += 1

            if self.hospitals_delivered == 3 or assigned_dest in ("PARKED", "OK"):
                if self.state == STATE_PARKING:
                    self.get_logger().info("[SERVER] Final destination confirmed by server. Parking search is already active.")
                else:
                    self.state = STATE_PARKING
                    self.park_search_dir = 1.0  
                    self.parking_side = None
                    self.park_slot_state = 0
                    self.parking_phase = 0
                    self.parking_start_time = self.system_clock_time
                    self.gap_start_time = 0.0
                    self.get_logger().info(f"[PARKING] Initiating Forward Nose-In Park.")
                return

            self.get_logger().warn(f"[SERVER] Next Target Assigned: '{assigned_dest}'. Resuming driving...")

            self.current_destination = assigned_dest
            self.server_ack_received = False
            self.server_retry_count = 0
            self.pending_location = None
            self.target_qr_detected = False
            self.state = STATE_LANE_FOLLOWING

    # ── Server communication helpers ──────────────────────────────────────────

    def _send_server_request(self):
        """
        Sends pending_location to the municipal server as an arrival notification.
        """
        self.uid_counter = (self.uid_counter + 1) % 256
        msg      = ServerCommunication()
        msg.src  = 1
        msg.dest = 2
        msg.uid  = self.uid_counter
        msg.ack  = 0
        msg.msg  = self.pending_location or ""
        self.publisher_server.publish(msg)
        self.server_request_time = self.system_clock_time

    def _server_retry_check(self):
        """
        Called from update_control_outputs at 10 Hz while STATE_WAITING_FOR_SERVER.
        """
        SERVER_MAX_FAST_RETRIES = 15
        SERVER_FAST_INTERVAL = 1.0
        SERVER_SLOW_INTERVAL = 5.0

        if self.server_ack_received:
            elapsed_since_ack = self.system_clock_time - self.server_ack_time
            if elapsed_since_ack > 15.0:
                self.server_ack_received = False
                self.server_retry_count = SERVER_MAX_FAST_RETRIES
            return

        interval = SERVER_FAST_INTERVAL if self.server_retry_count < SERVER_MAX_FAST_RETRIES else SERVER_SLOW_INTERVAL
        elapsed = self.system_clock_time - self.server_request_time

        if elapsed >= interval:
            self.server_retry_count += 1
            self._send_server_request()

    def send_server_update(self, text_msg):
        self.uid_counter = (self.uid_counter + 1) % 256
        server_msg      = ServerCommunication()
        server_msg.src  = 1
        server_msg.dest = 2
        server_msg.uid  = self.uid_counter
        server_msg.ack  = 0
        server_msg.msg  = text_msg
        self.publisher_server.publish(server_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
