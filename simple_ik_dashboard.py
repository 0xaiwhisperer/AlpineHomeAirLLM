#!/usr/bin/env python3
"""
Simple IK Dashboard - Single Arm Control
=========================================
Control one robot arm via interactive IK by dragging a target circle on screen.
"""

import os
import cv2
import json
import time
import threading
import numpy as np
from flask import Flask, Response, request, jsonify, render_template

# --- LeRobot imports ---
from lerobot.model.kinematics import RobotKinematics
from lerobot.processor import RobotAction, RobotObservation, RobotProcessorPipeline
from lerobot.processor.converters import (
    robot_action_observation_to_transition,
    robot_action_to_transition,
    transition_to_robot_action,
)
from lerobot.robots.so100_follower.config_so100_follower import SO100FollowerConfig
from lerobot.robots.so100_follower.robot_kinematic_processor import (
    EEBoundsAndSafety,
    ForwardKinematicsJointsToEE,
    InverseKinematicsEEToJoints,
)
from lerobot.robots.so100_follower.so100_follower import SO100Follower

# ============================================================
# CONFIG
# ============================================================

CAMERA_INDEX = 0
CAM_W, CAM_H = 1280, 720

# Single arm on /dev/ttyACM0
FOLLOWER_PORT = "/dev/ttyACM0"
FOLLOWER_ID = "my_awesome_follower_arm1"

URDF_PATH = "./SO101/so101_new_calib.urdf"
TARGET_FRAME_NAME = "gripper_frame_link"

# Control loop frequency
CONTROL_HZ = 30

# ============================================================
# GLOBAL STATE
# ============================================================

# Robot
follower = None
joint_names = []
kinematics = None
fk_pipeline = None  # Forward kinematics: joints -> EE position
ik_pipeline = None  # Inverse kinematics: EE position -> joints

# Target position (in robot workspace coordinates)
target_pos = [0.15, 0.0, 0.15]  # [x, y, z] in meters, default in front of robot
target_lock = threading.Lock()

# Current EE position (updated by FK)
current_ee_pos = [0.15, 0.0, 0.15]
current_ee_lock = threading.Lock()

# Control loop
control_active = False
control_thread = None

# Workspace bounds for mapping screen to robot coordinates
# Adjust these based on your robot's reach
WORKSPACE_X = [0.05, 0.25]  # meters (forward from robot base)
WORKSPACE_Y = [-0.15, 0.15]  # meters (left-right)
WORKSPACE_Z = [0.0, 0.30]    # meters (height)

# ============================================================
# ROBOT INIT
# ============================================================

def init_robot():
    global follower, joint_names, kinematics, fk_pipeline, ik_pipeline

    print(f"🔧 Initializing arm on {FOLLOWER_PORT}")

    # Initialize follower
    f_cfg = SO100FollowerConfig(
        port=FOLLOWER_PORT,
        id=FOLLOWER_ID,
        use_degrees=True,
    )
    follower = SO100Follower(f_cfg)
    follower.connect()
    joint_names = list(follower.bus.motors.keys())
    print(f"✅ Connected. Joints: {joint_names}")

    # Initialize kinematics
    kinematics = RobotKinematics(
        urdf_path=URDF_PATH,
        target_frame_name=TARGET_FRAME_NAME,
        joint_names=joint_names,
    )

    # Forward kinematics pipeline
    fk_pipeline = RobotProcessorPipeline[RobotAction, RobotAction](
        steps=[
            ForwardKinematicsJointsToEE(
                kinematics=kinematics,
                motor_names=joint_names,
            )
        ],
        to_transition=robot_action_to_transition,
        to_output=transition_to_robot_action,
    )

    # Inverse kinematics pipeline
    ik_pipeline = RobotProcessorPipeline[
        tuple[RobotAction, RobotObservation], RobotAction
    ](
        steps=[
            EEBoundsAndSafety(
                end_effector_bounds={
                    "min": [WORKSPACE_X[0], WORKSPACE_Y[0], WORKSPACE_Z[0]],
                    "max": [WORKSPACE_X[1], WORKSPACE_Y[1], WORKSPACE_Z[1]]
                },
                max_ee_step_m=0.05,  # Max 5cm per step for safety
            ),
            InverseKinematicsEEToJoints(
                kinematics=kinematics,
                motor_names=joint_names,
                initial_guess_current_joints=True,
            ),
        ],
        to_transition=robot_action_observation_to_transition,
        to_output=transition_to_robot_action,
    )

    print("✅ Kinematics initialized")

# ============================================================
# CONTROL LOOP
# ============================================================

def control_loop():
    """
    Main control loop: reads target position, computes IK, sends commands to robot
    """
    global control_active, current_ee_pos

    print("🤖 Control loop started")

    while control_active:
        try:
            t0 = time.perf_counter()

            # Get current joint positions
            robot_obs = follower.get_observation()

            # Compute forward kinematics to get current EE position
            joint_action = {f"{j}.pos": robot_obs.get(f"{j}.pos", 0.0) for j in joint_names}
            ee_action = fk_pipeline(joint_action)

            # Extract current EE position
            with current_ee_lock:
                current_ee_pos = [
                    ee_action.get("end_effector.x", 0.15),
                    ee_action.get("end_effector.y", 0.0),
                    ee_action.get("end_effector.z", 0.15),
                ]

            # Get target position
            with target_lock:
                target = target_pos.copy()

            # Create target action
            target_action = {
                "end_effector.x": target[0],
                "end_effector.y": target[1],
                "end_effector.z": target[2],
                "end_effector.roll": 0.0,
                "end_effector.pitch": 0.0,
                "end_effector.yaw": 0.0,
            }

            # Compute IK to get joint commands
            try:
                follower_action = ik_pipeline((target_action, robot_obs))

                # Send to robot
                follower.send_action(follower_action)
            except Exception as e:
                print(f"⚠️ IK failed: {e}")

            # Maintain control rate
            elapsed = time.perf_counter() - t0
            sleep = (1.0 / CONTROL_HZ) - elapsed
            if sleep > 0:
                time.sleep(sleep)

        except Exception as e:
            print(f"⚠️ Control loop error: {e}")
            time.sleep(0.1)

    print("🤖 Control loop stopped")

# ============================================================
# COORDINATE MAPPING
# ============================================================

def screen_to_workspace(x_norm, y_norm):
    """
    Map normalized screen coordinates [0,1] to robot workspace coordinates
    x_norm: 0 (left) to 1 (right)
    y_norm: 0 (top) to 1 (bottom)

    Returns: [x, y, z] in meters
    """
    # Map x_norm to workspace Y (left-right)
    ws_y = WORKSPACE_Y[0] + x_norm * (WORKSPACE_Y[1] - WORKSPACE_Y[0])

    # Map y_norm to workspace Z (height, inverted because screen Y increases downward)
    ws_z = WORKSPACE_Z[1] - y_norm * (WORKSPACE_Z[1] - WORKSPACE_Z[0])

    # Keep X (forward distance) at middle of range
    ws_x = (WORKSPACE_X[0] + WORKSPACE_X[1]) / 2.0

    return [ws_x, ws_y, ws_z]

def workspace_to_screen(pos):
    """
    Map robot workspace coordinates to normalized screen coordinates
    Returns: (x_norm, y_norm)
    """
    x, y, z = pos

    # Map workspace Y to screen X
    x_norm = (y - WORKSPACE_Y[0]) / (WORKSPACE_Y[1] - WORKSPACE_Y[0])

    # Map workspace Z to screen Y (inverted)
    y_norm = 1.0 - (z - WORKSPACE_Z[0]) / (WORKSPACE_Z[1] - WORKSPACE_Z[0])

    return (x_norm, y_norm)

# ============================================================
# VIDEO FEED WITH OVERLAY
# ============================================================

def draw_overlay(frame):
    """
    Draw target position (red circle) and current EE position (green circle)
    """
    h, w = frame.shape[:2]

    # Get positions
    with target_lock:
        target = target_pos.copy()
    with current_ee_lock:
        current = current_ee_pos.copy()

    # Convert to screen coordinates
    target_screen = workspace_to_screen(target)
    current_screen = workspace_to_screen(current)

    # Convert to pixel coordinates
    target_px = (int(target_screen[0] * w), int(target_screen[1] * h))
    current_px = (int(current_screen[0] * w), int(current_screen[1] * h))

    # Draw current EE position (green)
    cv2.circle(frame, current_px, 12, (0, 255, 0), -1, cv2.LINE_AA)
    cv2.circle(frame, current_px, 15, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(frame, "EE", (current_px[0] + 20, current_px[1]),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    # Draw target position (red)
    cv2.circle(frame, target_px, 15, (0, 0, 255), -1, cv2.LINE_AA)
    cv2.circle(frame, target_px, 18, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(frame, "Target", (target_px[0] + 20, target_px[1]),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    # Draw line connecting them
    cv2.line(frame, current_px, target_px, (255, 255, 0), 2, cv2.LINE_AA)

    # Draw workspace bounds
    tl = (int(0 * w), int(0 * h))
    br = (int(1 * w), int(1 * h))
    cv2.rectangle(frame, tl, br, (100, 100, 100), 2)

    # Display position info
    info_y = 30
    cv2.putText(frame, f"Target: X={target[0]:.3f} Y={target[1]:.3f} Z={target[2]:.3f}",
                (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    info_y += 30
    cv2.putText(frame, f"Current: X={current[0]:.3f} Y={current[1]:.3f} Z={current[2]:.3f}",
                (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    info_y += 30

    # Distance to target
    dist = np.linalg.norm(np.array(target) - np.array(current))
    cv2.putText(frame, f"Distance: {dist*1000:.1f}mm",
                (10, info_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    return frame

# ============================================================
# FLASK APP
# ============================================================

app = Flask(
    __name__,
    static_folder="static",
    template_folder="templates",
)

@app.route("/")
def index():
    return render_template("simple_ik_dashboard.html")

@app.route("/video")
def video():
    cap = cv2.VideoCapture(CAMERA_INDEX)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_H)

    def gen():
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            frame = cv2.resize(frame, (CAM_W, CAM_H))
            frame_out = draw_overlay(frame)
            _, buf = cv2.imencode(".jpg", frame_out)
            yield (
                b"--frame\r\nContent-Type:image/jpeg\r\n\r\n"
                + buf.tobytes()
                + b"\r\n"
            )

    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")

# ============================================================
# API ENDPOINTS
# ============================================================

@app.route("/control/start", methods=["POST"])
def api_control_start():
    global control_active, control_thread
    if control_active:
        return jsonify({"status": "Already running"})

    control_active = True
    control_thread = threading.Thread(target=control_loop, daemon=True)
    control_thread.start()
    print("▶️ Control started")
    return jsonify({"status": "Control started"})

@app.route("/control/stop", methods=["POST"])
def api_control_stop():
    global control_active
    control_active = False
    print("⏹ Control stopped")
    return jsonify({"status": "Control stopped"})

@app.route("/control/status")
def api_control_status():
    with target_lock:
        target = target_pos.copy()
    with current_ee_lock:
        current = current_ee_pos.copy()

    return jsonify({
        "active": control_active,
        "target": target,
        "current": current,
    })

@app.route("/target/set", methods=["POST"])
def api_set_target():
    """
    Set target position from normalized screen coordinates
    Expects JSON: {"x": 0.0-1.0, "y": 0.0-1.0}
    """
    data = request.get_json() or {}
    x_norm = float(data.get("x", 0.5))
    y_norm = float(data.get("y", 0.5))

    # Clamp to valid range
    x_norm = max(0.0, min(1.0, x_norm))
    y_norm = max(0.0, min(1.0, y_norm))

    # Convert to workspace coordinates
    new_target = screen_to_workspace(x_norm, y_norm)

    with target_lock:
        target_pos[:] = new_target

    return jsonify({
        "status": "Target updated",
        "target": new_target,
        "screen": {"x": x_norm, "y": y_norm}
    })

@app.route("/workspace/bounds")
def api_workspace_bounds():
    """Return workspace bounds for reference"""
    return jsonify({
        "x": WORKSPACE_X,
        "y": WORKSPACE_Y,
        "z": WORKSPACE_Z,
    })

# ============================================================
# MAIN
# ============================================================

if __name__ == "__main__":
    print("🔧 Initializing robot...")
    init_robot()
    print("🌐 Dashboard available at: http://0.0.0.0:5000")
    print("📍 Click/drag the video feed to set target position")
    app.run(host="0.0.0.0", port=5000, threaded=True, debug=True)
