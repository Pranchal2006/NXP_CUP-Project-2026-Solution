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

"""
municipal_server.py
═══════════════════
NXP Autonomous Medical Response — Municipality Server Node.

This node simulates the official Municipality Server that coordinates
patient pick-up and hospital assignment for the B3RB buggy.

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
FULL PROTOCOL (per official NXP specification)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

PATIENT ARRIVAL (buggy stops and sends request):
  ┌─ Buggy → Server  {src:1, dest:2, uid:U1, ack:0, msg:"A"}
  │   Server receives → waits up to 80ms
  ├─ Server → Buggy  {src:2, dest:1, uid:U1, ack:1, msg:""}   ← Immediate ACK
  │   Server verifies (≈1 second)
  ├─ Server → Buggy  {src:2, dest:1, uid:U2, ack:0, msg:"X"}  ← Hospital assignment
  │   Buggy has up to 1 second to ACK
  └─ Buggy → Server  {src:1, dest:2, uid:U2, ack:1, msg:""}   ← Buggy confirms
     If no ACK within 1s: server resends assignment (repeat until confirmed)

HOSPITAL ARRIVAL (buggy scans hospital QR → sends request):
  ┌─ Buggy → Server  {src:1, dest:2, uid:U3, ack:0, msg:"X"}
  │   Server receives → waits up to 80ms
  ├─ Server → Buggy  {src:2, dest:1, uid:U3, ack:1, msg:""}   ← Immediate ACK only
  │   (No further assignment — buggy advances to next patient internally)
  └─ Server logs the hospital delivery.

RANDOMIZATION:
  At startup, the server randomly shuffles [X, Y, Z] and assigns them to
  [A, B, C] in order.  No hospital or patient is ever repeated.

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
NOTE: This node NEVER modifies b3rb_ros_line_follower.py.
      The buggy code is left completely unchanged.
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
"""

import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from synapse_msgs.msg import ServerCommunication

# ── ROS QoS ──────────────────────────────────────────────────────────────────
QOS_PROFILE_DEFAULT = 10

# ── Entity IDs ────────────────────────────────────────────────────────────────
BUGGY_ID  = 1
SERVER_ID = 2

# ── Protocol timing constants ─────────────────────────────────────────────────
IMMEDIATE_ACK_DELAY_S  = 0.080   # Max 80 ms before sending immediate ACK
VERIFICATION_DELAY_S   = 1.000   # ≈1 s "server verification" before sending assignment
BUGGY_ACK_TIMEOUT_S    = 1.000   # Buggy must ACK within 1 s or server resends
MAX_RESEND_ATTEMPTS    = 20      # Safety cap; prevents infinite retry loops

# ── QR payload → building letter (mirrors the buggy's map) ───────────────────
QR_TO_LETTER_MAP = {
    "PATIENT_1": "A",  "HOSPITAL_1": "X",
    "PATIENT_2": "B",  "HOSPITAL_2": "Y",
    "PATIENT_3": "C",  "HOSPITAL_3": "Z",
    "PATIENT 1": "A",  "HOSPITAL 1": "X",
    "PATIENT 2": "B",  "HOSPITAL 2": "Y",
    "PATIENT 3": "C",  "HOSPITAL 3": "Z",
}

# ── Internal state-machine phases ─────────────────────────────────────────────
PHASE_IDLE              = "IDLE"
PHASE_SEND_IMM_ACK      = "SEND_IMMEDIATE_ACK"      # Waiting 80ms before ACK
PHASE_VERIFICATION      = "VERIFICATION"            # Waiting 1s before assignment
PHASE_WAIT_BUGGY_ACK    = "WAIT_BUGGY_ACK"          # Waiting for buggy to ACK


class MunicipalServer(Node):
    """
    Municipality Server for the NXP Autonomous Medical Response Challenge.

    Responsibilities
    ────────────────
    1. At startup, randomly assign each patient (A, B, C) to a unique
       hospital (X, Y, Z) — no repeats.

    2. When the buggy sends a PATIENT arrival request:
       • Within 80ms: send immediate ACK (no location info yet).
       • After ~1s verification: send the assigned hospital letter.
       • If buggy does not ACK within 1s: resend the assignment.

    3. When the buggy sends a HOSPITAL arrival request:
       • Within 80ms: send immediate ACK only.
       • No further assignment — the buggy navigates to the next patient
         using its internal NEXT_DESTINATION_MAP.

    4. Track and log mission progress until all 3 deliveries are complete.
    """

    def __init__(self):
        super().__init__('municipal_server')

        # ── Subscriptions ─────────────────────────────────────────────
        self.sub_comm = self.create_subscription(
            ServerCommunication,
            '/ServerCommunication',
            self.server_comm_callback,
            QOS_PROFILE_DEFAULT,
        )
        self.sub_qr = self.create_subscription(
            String,
            '/qr_detection',
            self.qr_detection_callback,
            QOS_PROFILE_DEFAULT,
        )

        # ── Publisher ─────────────────────────────────────────────────
        self.pub_comm = self.create_publisher(
            ServerCommunication,
            '/ServerCommunication',
            QOS_PROFILE_DEFAULT,
        )

        # ── Random, no-repeat hospital assignments ────────────────────
        hospital_pool = ['X', 'Y', 'Z']
        random.shuffle(hospital_pool)
        self.patient_to_hospital = {
            'A': hospital_pool[0],
            'B': hospital_pool[1],
            'C': hospital_pool[2],
        }

        # ── Protocol state ────────────────────────────────────────────
        self.phase              = PHASE_IDLE
        self.phase_start_time   = 0.0
        self.uid_counter        = 200         # Monotonic UID for server-originated messages

        # Active request context (valid during non-IDLE phases)
        self.active_patient          = None   # e.g. "A"
        self.active_hospital         = None   # e.g. "X"
        self.active_buggy_req_uid    = None   # UID from buggy's request → used in IMM-ACK
        self.active_assignment_uid   = None   # UID of the assignment message we sent
        self.resend_count            = 0

        # ── Mission tracking ──────────────────────────────────────────
        self.patients_assigned  = {}    # { patient_letter: hospital_letter }
        self.hospitals_reached  = set() # Hospital letters confirmed arrived at
        self.delivery_log       = {}    # { patient_letter: hospital_letter }
        self.mission_complete   = False

        # ── Next-patient pool (randomly assigned after each hospital delivery) ─
        # Starts with [B, C]; A is always the first patient by default.
        # After each hospital delivery the server randomly picks from this list.
        self.remaining_patients   = ['B', 'C']  # Patients not yet visited
        self.active_type          = None         # 'patient' | 'hospital'
        self.last_sent_assignment = None         # Letter last sent to buggy (for PARKED check)

        # ── 10 Hz update timer ────────────────────────────────────────
        self.update_timer = self.create_timer(0.1, self._update)

        # ── Startup banner ────────────────────────────────────────────
        self.get_logger().warn(
            f"\n"
            f"╔══════════════════════════════════════════════════════╗\n"
            f"║      MUNICIPAL SERVER — NXP MEDICAL RESPONSE         ║ \n"
            f"╚══════════════════════════════════════════════════════╝\n"
            f"  Random hospital assignments generated:\n"
            f"    Patient A  →  Hospital {self.patient_to_hospital['A']}\n"
            f"    Patient B  →  Hospital {self.patient_to_hospital['B']}\n"
            f"    Patient C  →  Hospital {self.patient_to_hospital['C']}\n"
            f"  Waiting for buggy to arrive at Patient A..."
        )

    # ══════════════════════════════════════════════════════════════════════════
    # UTILITY
    # ══════════════════════════════════════════════════════════════════════════

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _next_uid(self) -> int:
        self.uid_counter += 1
        return self.uid_counter

    # ══════════════════════════════════════════════════════════════════════════
    # CALLBACK — /ServerCommunication  (messages FROM the buggy)
    # ══════════════════════════════════════════════════════════════════════════

    def server_comm_callback(self, msg: ServerCommunication):
        """
        Receive and classify messages from the buggy.

        Only processes messages where dest == SERVER_ID (2) and src == BUGGY_ID (1).
        Two message types are expected from the buggy:
          • ack=0, msg="A"/"B"/"C"  → Patient arrival request
          • ack=0, msg="X"/"Y"/"Z"  → Hospital arrival request
          • ack=1                    → Buggy acknowledged our hospital assignment
        """
        # Ignore messages not addressed to this server
        if msg.dest != SERVER_ID:
            return
        # Ignore our own echo (same topic, different src)
        if msg.src == SERVER_ID:
            return

        now    = self._now()
        letter = msg.msg.strip().upper()

        # ── Case A: Buggy ACK for our assignment ──────────────────────
        if msg.ack == 1:
            if (self.phase == PHASE_WAIT_BUGGY_ACK
                    and msg.uid == self.active_assignment_uid):
                if self.active_type == 'patient':
                    self.get_logger().warn(
                        f"[SERVER] ✓ Buggy confirmed: Patient '{self.active_patient}' → "
                        f"Hospital '{self.last_sent_assignment}' "
                        f"(uid={msg.uid}, resends={self.resend_count})."
                    )
                    self.patients_assigned[self.active_patient] = self.last_sent_assignment
                else:
                    self.get_logger().warn(
                        f"[SERVER] ✓ Buggy confirmed next destination: '{self.last_sent_assignment}' "
                        f"(uid={msg.uid}, resends={self.resend_count})."
                    )
                    if self.last_sent_assignment == 'PARKED':
                        self.get_logger().warn(
                            "[SERVER] ★ ALL 3 DELIVERIES COMPLETE — MISSION SUCCESSFUL! ★"
                        )
                        self.mission_complete = True
                self._log_progress()
                self._reset_phase()
            return

        # ── Case B: Buggy arrival request (ack=0) ────────────────────
        if msg.ack == 0 and letter:

            # ── Patient arrival ───────────────────────────────────────
            if letter in ('A', 'B', 'C'):
                if letter in self.patients_assigned:
                    self.get_logger().warn(
                        f"[SERVER] Patient '{letter}' already handled. "
                        f"Ignoring duplicate arrival."
                    )
                    return
                if self.phase != PHASE_IDLE:
                    self.get_logger().warn(
                        f"[SERVER] Busy (phase={self.phase}). "
                        f"Ignoring arrival for '{letter}'."
                    )
                    return

                self.get_logger().warn(
                    f"[SERVER] ← Buggy arrived at Patient '{letter}' "
                    f"(uid={msg.uid}). Starting protocol..."
                )
                self.active_type          = 'patient'   # Track request type
                self.active_patient       = letter
                self.active_hospital      = self.patient_to_hospital[letter]
                self.active_buggy_req_uid = msg.uid
                self.resend_count         = 0
                self.phase                = PHASE_SEND_IMM_ACK
                self.phase_start_time     = now

            # ── Hospital arrival ──────────────────────────────────────
            elif letter in ('X', 'Y', 'Z'):
                if letter in self.hospitals_reached:
                    self.get_logger().warn(
                        f"[SERVER] Hospital '{letter}' already processed. Ignoring duplicate."
                    )
                    return
                if self.phase != PHASE_IDLE:
                    self.get_logger().warn(
                        f"[SERVER] Busy (phase={self.phase}). Ignoring hospital arrival for '{letter}'."
                    )
                    return

                self.hospitals_reached.add(letter)

                # ── Delivery confirmation log ──────────────────────────────
                # Find which patient this hospital was assigned to and log it
                delivered_patient = next(
                    (p for p, h in self.patient_to_hospital.items() if h == letter), '?'
                )
                self.delivery_log[delivered_patient] = letter
                self.get_logger().warn(
                    f"\n"
                    f"  ✅ DELIVERY CONFIRMED \n"
                    f"     Patient {delivered_patient} → Hospital {letter}  ✔\n"
                    f"  ({len(self.delivery_log)}/3 patients delivered)"
                )
                self._log_progress()

                # Determine what to send after verification:
                # still patients left → next random patient; else → PARKED
                if self.remaining_patients:
                    next_patient = random.choice(self.remaining_patients)
                    self.remaining_patients.remove(next_patient)
                    next_assignment = next_patient
                    self.get_logger().warn(
                        f"[SERVER] Next patient randomly selected from pool: "
                        f"'{next_assignment}'. "
                        f"Starting protocol (ACK → verify → assign)..."
                    )
                else:
                    next_assignment = "PARKED"
                    self.get_logger().warn(
                        f"[SERVER] All 3 patients delivered! "
                        f"Sending PARKED command to buggy after verification."
                    )

                self.active_type          = 'hospital'
                self.active_patient       = None
                self.active_hospital      = next_assignment
                self.active_buggy_req_uid = msg.uid
                self.resend_count         = 0
                self.phase                = PHASE_SEND_IMM_ACK
                self.phase_start_time     = now

    # ══════════════════════════════════════════════════════════════════════════
    # CALLBACK — /qr_detection  (passive hospital-arrival monitor)
    # ══════════════════════════════════════════════════════════════════════════

    def qr_detection_callback(self, msg: String):
        """
        Passively monitor QR scans so the server can track hospital arrivals
        even if the buggy does not send an explicit ServerCommunication message.
        """
        raw = msg.data.strip()
        if not raw:
            return

        clean  = (
            raw.replace("{", "").replace("}", "")
               .replace("LOC:", "").strip().upper()
        )
        letter = QR_TO_LETTER_MAP.get(clean, clean)

        # Only care about hospitals we haven't seen yet
        if letter in ('X', 'Y', 'Z') and letter not in self.hospitals_reached:
            self.get_logger().info(
                f"[SERVER] QR monitor: buggy scanned Hospital '{letter}'."
            )
            # Actual protocol ACK is sent from server_comm_callback when the
            # buggy explicitly sends a ServerCommunication message.

    # ══════════════════════════════════════════════════════════════════════════
    # 10 Hz UPDATE — phased protocol execution
    # ══════════════════════════════════════════════════════════════════════════

    def _update(self):
        """
        Runs at 10 Hz.  Advances the state machine through timed phases:

        IDLE              — nothing to do.
        SEND_IMM_ACK      — once 80 ms elapsed → send immediate ACK, enter VERIFICATION.
        VERIFICATION      — once 1.0 s elapsed → send hospital assignment, enter WAIT_BUGGY_ACK.
        WAIT_BUGGY_ACK    — once 1.0 s elapsed without ACK → resend (up to MAX_RESEND_ATTEMPTS).
        """
        if self.phase == PHASE_IDLE or self.mission_complete:
            return

        now     = self._now()
        elapsed = now - self.phase_start_time

        # ── PHASE: SEND_IMMEDIATE_ACK ─────────────────────────────────
        if self.phase == PHASE_SEND_IMM_ACK:
            if elapsed >= IMMEDIATE_ACK_DELAY_S:
                self._publish_immediate_ack(self.active_buggy_req_uid)
                self.phase            = PHASE_VERIFICATION
                self.phase_start_time = now

        # ── PHASE: VERIFICATION ───────────────────────────────────────
        elif self.phase == PHASE_VERIFICATION:
            if elapsed >= VERIFICATION_DELAY_S:
                self._publish_assignment()
                self.phase            = PHASE_WAIT_BUGGY_ACK
                self.phase_start_time = now

        # ── PHASE: WAIT_BUGGY_ACK ─────────────────────────────────────
        elif self.phase == PHASE_WAIT_BUGGY_ACK:
            if elapsed >= BUGGY_ACK_TIMEOUT_S:
                if self.resend_count < MAX_RESEND_ATTEMPTS:
                    self.resend_count += 1
                    if self.active_type == 'patient':
                        self.get_logger().warn(
                            f"[SERVER] No ACK from buggy. Resending hospital assignment: "
                            f"Patient '{self.active_patient}' → Hospital '{self.active_hospital}' "
                            f"(attempt {self.resend_count}/{MAX_RESEND_ATTEMPTS})..."
                        )
                    else:
                        self.get_logger().warn(
                            f"[SERVER] No ACK from buggy. Resending next destination: "
                            f"'{self.active_hospital}' "
                            f"(attempt {self.resend_count}/{MAX_RESEND_ATTEMPTS})..."
                        )
                    self._publish_assignment()
                    self.phase_start_time = now
                else:
                    self.get_logger().error(
                        f"[SERVER] Buggy failed to ACK after {MAX_RESEND_ATTEMPTS} "
                        f"attempts. Marking assignment as done and moving on."
                    )
                    if self.active_type == 'patient' and self.active_patient:
                        self.patients_assigned[self.active_patient] = self.active_hospital
                    self._log_progress()
                    self._reset_phase()

    # ══════════════════════════════════════════════════════════════════════════
    # PROTOCOL MESSAGE PUBLISHERS
    # ══════════════════════════════════════════════════════════════════════════

    def _publish_immediate_ack(self, request_uid: int):
        """
        Step 1 — Immediate ACK (≤80ms after arrival message).
        {src:2, dest:1, uid:<request_uid>, ack:1, msg:""}
        Confirms receipt only — no location information.
        """
        ack          = ServerCommunication()
        ack.src      = SERVER_ID
        ack.dest     = BUGGY_ID
        ack.uid      = request_uid
        ack.ack      = 1
        ack.msg      = ""
        self.pub_comm.publish(ack)
        self.get_logger().info(
            f"[SERVER] → Immediate ACK sent (uid={request_uid}, "
            f"elapsed={self._now() - self.phase_start_time:.3f}s)"
        )

    def _publish_assignment(self):
        """
        Step 2 — Send assignment after ~1s verification.
        For patient arrivals : sends the pre-determined hospital letter (e.g. "X").
        For hospital arrivals: sends the next randomly selected patient (e.g. "B")
                               or "PARKED" if all 3 patients have been delivered.
        {src:2, dest:1, uid:<new_uid>, ack:0, msg:"X" | "B" | "PARKED"}
        """
        uid                        = self._next_uid()
        self.active_assignment_uid = uid
        self.last_sent_assignment  = self.active_hospital   # active_hospital holds the assignment

        assign      = ServerCommunication()
        assign.src  = SERVER_ID
        assign.dest = BUGGY_ID
        assign.uid  = uid
        assign.ack  = 0
        assign.msg  = self.active_hospital
        self.pub_comm.publish(assign)

        if self.active_type == 'patient':
            self.get_logger().warn(
                f"[SERVER] → Hospital assignment sent: "
                f"Patient '{self.active_patient}' → Hospital '{self.active_hospital}' "
                f"(uid={uid})"
            )
        else:
            self.get_logger().warn(
                f"[SERVER] → Next destination sent after hospital delivery: "
                f"'{self.active_hospital}' "
                f"({'FINAL — PARK' if self.active_hospital == 'PARKED' else 'next patient'}) "
                f"(uid={uid})"
            )

    # ══════════════════════════════════════════════════════════════════════════
    # HELPERS
    # ══════════════════════════════════════════════════════════════════════════

    def _reset_phase(self):
        """Clear active-request context and return to IDLE."""
        self.phase                = PHASE_IDLE
        self.active_patient       = None
        self.active_hospital      = None
        self.active_buggy_req_uid = None
        self.active_assignment_uid = None
        self.resend_count         = 0

    def _log_progress(self):
        """Print a formatted mission-status summary."""
        assigned_str  = ", ".join(
            f"{p}→{h}" for p, h in sorted(self.patients_assigned.items())
        ) or "none"
        delivered_str = ", ".join(sorted(self.hospitals_reached)) or "none"
        self.get_logger().info(
            f"[SERVER] ── Mission Status ──────────────────────────\n"
            f"  Assigned  : {assigned_str} ({len(self.patients_assigned)}/3)\n"
            f"  Delivered : {delivered_str} ({len(self.hospitals_reached)}/3)\n"
            f"  Schedule  : A→{self.patient_to_hospital['A']}, "
            f"B→{self.patient_to_hospital['B']}, "
            f"C→{self.patient_to_hospital['C']}\n"
            f"  ────────────────────────────────────────────────────"
        )


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = MunicipalServer()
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
