# Server Communication and Mission Testing Guide

## Overview

This project includes two server implementations for
testing the NXP Cup India 2026 Autonomous Medical
Response Challenge.

## 1. Fixed Mission Testing Server

File: src/run_server.py

This server is designed for initial development,
debugging and fixed-route mission testing.

### Default Mission Sequence

A -> X -> B -> Y -> C -> Z -> OK

### Features

- Predefined patient and hospital assignments
- Immediate request acknowledgement
- Duplicate request UID detection
- Automatic message retransmission
- One-second retry interval
- Maximum five retries
- PARKED request handling

### Execution

After building and sourcing the ROS 2 workspace:

```bash
cd ~/cognipilot/cranium
source install/setup.bash
python3 run_server.py
```

Copy run_server.py from the repository's src directory
to the cranium workspace root before execution.

## 2. Randomized Municipal Server

File:
src/b3rb_ros_line_follower/b3rb_ros_line_follower/b3rb_ros_line_follower/municipal_server.py

This server simulates randomized medical response
missions for testing autonomous navigation under
different patient and hospital assignments.

### Random Mission Generation

- Three patients: A, B and C
- Three hospitals: X, Y and Z
- Patient A is the initial destination
- Hospital assignments are randomly shuffled
- Each patient is assigned a unique hospital
- Remaining patients are randomly selected
- Twelve possible mission sequences
- PARKED command after the final hospital delivery

### Example Mission

A -> Z -> C -> X -> B -> Y -> PARKED

### Features

- Random patient-to-hospital assignments
- ROS 2 communication
- Acknowledgement-based communication protocol
- Simulated one-second verification delay
- Automatic retransmission of assignments
- Maximum twenty resend attempts
- Passive QR detection monitoring
- Delivery and mission progress logging

### Execution

After building and sourcing the workspace:

```bash
cd ~/cognipilot/cranium
source install/setup.bash
python3 src/b3rb_ros_line_follower/b3rb_ros_line_follower/b3rb_ros_line_follower/municipal_server.py
```

Restart the municipal server to generate a new
randomized mission. A previously generated mission
may occur again.

## 3. Communication Interface

ROS 2 topic:

/ServerCommunication

Message type:

synapse_msgs/msg/ServerCommunication

### Message Fields

- src: Source entity ID
- dest: Destination entity ID
- uid: Message identifier
- ack: Acknowledgement flag
- msg: Location or mission command

Entity IDs:

- Buggy: 1
- Server: 2

## 4. Testing Procedure

1. Build and source the ROS 2 workspace.
2. Launch the modified Raceway_1 simulation.
3. Start the required perception nodes.
4. Start one testing server.
5. Start the autonomous navigation node.
6. Monitor patient and hospital arrivals.
7. Verify mission completion.
8. Restart the randomized server for another test.

## 5. Important Notes

- Do not run both servers simultaneously.
- Both servers use the same communication topic.
- Use the fixed server for initial debugging.
- Use the municipal server for randomized testing.
- The municipal server monitors /qr_detection.
- The municipal server targets an 80 ms ACK delay,
  but its 10 Hz timer does not guarantee this deadline.
- Mission completion logs do not independently
  verify physical delivery or successful parking.
- Compatibility with the buggy navigation logic
  should be verified through simulation testing.

This documentation describes the implemented
testing servers and does not certify compliance
with the official competition protocol.
