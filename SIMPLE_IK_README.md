# Simple IK Dashboard

A simplified single-arm robot controller with interactive inverse kinematics.

## Features

- ✅ Control one robot arm (connected to `/dev/ttyACM0`)
- ✅ Interactive drag-and-drop IK control
- ✅ Real-time visual feedback with red target circle and green end effector position
- ✅ Live camera feed with overlay
- ✅ Clean, modern web interface

## How It Works

1. **Red Circle** = Target position (where you want the end effector to go)
2. **Green Circle** = Current end effector position
3. **Yellow Line** = Distance between target and current position

Simply click or drag anywhere on the video feed to move the red target circle. The robot's end effector will automatically follow!

## Installation

Make sure you have all the dependencies from the main project:

```bash
pip install flask opencv-python numpy
# + lerobot and robot dependencies
```

## Usage

1. **Start the dashboard:**
   ```bash
   python3 simple_ik_dashboard.py
   ```

2. **Open your browser:**
   ```
   http://localhost:5000
   ```

3. **Click "Start"** to activate the IK controller

4. **Click or drag** on the video feed to set target positions

5. **Click "Stop"** when done

## Configuration

Edit these variables in `simple_ik_dashboard.py` to adjust the workspace:

```python
# Workspace bounds (in meters)
WORKSPACE_X = [0.05, 0.25]  # Forward from robot base
WORKSPACE_Y = [-0.15, 0.15]  # Left-right
WORKSPACE_Z = [0.0, 0.30]    # Height
```

Adjust these based on your robot's actual reach and safe operating area.

## Safety

- The IK pipeline includes safety bounds checking
- Maximum step size is limited to 5cm per control loop iteration
- End effector bounds are enforced to prevent the robot from reaching unsafe positions

## Troubleshooting

**Robot not moving:**
- Check that `/dev/ttyACM0` is the correct port
- Verify the robot is powered on and connected
- Check the browser console for errors

**Target not updating:**
- Make sure you clicked "Start" first
- Check that the camera feed is loading properly
- Verify the Flask server is running

**Jerky movements:**
- Adjust `CONTROL_HZ` (default: 30) to change control loop frequency
- Modify `max_ee_step_m` in the IK pipeline for smoother/faster motion

## Differences from Original

This simplified version removes:
- ❌ Dual-arm control
- ❌ Leader arms (teleop)
- ❌ Recording/playback
- ❌ Laundry folding features
- ❌ Segmentation
- ❌ Reference points and angle calculations

And focuses on:
- ✅ Single arm control
- ✅ Interactive IK
- ✅ Simple, clean interface
- ✅ Real-time visual feedback
