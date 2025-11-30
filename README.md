# Warehouse Inspection with GPS-Denied SLAM

Autonomous drone warehouse inspection system using visual-inertial SLAM for GPS-denied navigation.

## Overview

| Control Panel | Live Execution | Results |
|:-------------:|:--------------:|:-------:|
| ![UI](./resources/UI) | ![App](./resources/AppExecution) | ![Report](./resources/ImageReport.jpeg) |
| Interactive trajectory selection | Real-time SLAM navigation | Captured images & metrics |

## Demo Video

<p align="center">
  <a href="https://youtu.be/LRTgLQp9AR8">
    <img src="https://img.youtube.com/vi/LRTgLQp9AR8/0.jpg" alt="Watch Demo Video">
  </a>
</p>

<p align="center"><em>Click the image above to watch the full demonstration video</em></p>

## Quick Start

### Installation

1. **Install Isaac Sim 4.0+**
   ```bash
   # Download from NVIDIA: https://developer.nvidia.com/isaac-sim
   # Follow official installation guide
   ```

2. **Install Pegasus Simulator**
   ```bash
   git clone https://github.com/PegasusSimulator/PegasusSimulator.git
   cd PegasusSimulator
   ./install.sh
   ```

3. **Add this script to Pegasus**
   ```bash
   # Copy warehouse_inspection_slam.py to PegasusSimulator/examples/
   cp warehouse_inspection_slam.py PegasusSimulator/examples/
   ```

4. **Run Warehouse Inspection**
   ```bash
   cd PegasusSimulator
   isaac_run examples/warehouse_inspection_slam.py
   ```

## Features

- **GPS-Denied Navigation**: Visual-inertial SLAM for indoor environments
- **5 Trajectory Patterns**: U-Shape, Zigzag, Spiral, Grid, Lawnmower
- **Automatic Image Capture**: Photos saved at each waypoint
- **Real-time SLAM Metrics**: Sub-centimeter accuracy tracking
- **Interactive UI**: Control panel for pattern selection and execution

## Usage

### Control Panel

<p align="center">
  <img src="./resources/UI" alt="Control Interface" width="50%">
</p>

1. **Launch** the simulation (wait for UI to load)
2. **Select** trajectory pattern (click button - it turns green)
3. **Press START** to begin inspection
4. **Press STOP** to halt and reset
5. **Images** saved to `examples/inspection_images_YYYYMMDD_HHMMSS/`

### Execution

<p align="center">
  <img src="./resources/AppExecution" alt="Running Inspection">
</p>

## Trajectory Patterns

| Pattern | Waypoints | Time | Use Case |
|---------|-----------|------|----------|
| **U-Shape** | ~16 | 2-3min | Quick inspection |
| **Zigzag** | ~30 | 4-5min | Detailed shelf scanning |
| **Spiral** | ~22 | 3-4min | Smooth video capture |
| **Grid** | ~65 | 8-10min | Complete 3D mapping |
| **Lawnmower** | ~18 | 3-4min | Systematic coverage |

## System Architecture

### SLAM System
```python
SimpleSLAM
├── Visual-Inertial Odometry (Camera + IMU)
├── Exponential filter for position estimation
├── Drift correction (aggressive mode)
└── Loop closure detection
```

### Controller
```python
SLAMController(Backend)
├── Waypoint navigation
├── Trajectory generation (5 patterns)
├── Camera control & image capture
├── Collision avoidance
└── SLAM position tracking
```

### UI Control Panel
```python
InspectionControlUI
├── START/STOP buttons
├── Trajectory pattern selection (5 options)
├── Real-time status display
└── Selected pattern indicator
```

## Code Structure

```
examples/warehouse_inspection_slam.py
├── SimpleSLAM                    # SLAM system (lines 47-223)
│   ├── update()                  # Position estimation
│   ├── correct_drift()           # Drift correction
│   └── detect_loop_closure()     # Loop detection
│
├── InspectionControlUI           # UI panel (lines 225-240)
│   ├── _build_ui()               # Build control panel
│   ├── _on_trajectory_button_clicked()  # Pattern selection
│   ├── _on_start_clicked()       # Start simulation
│   └── _on_stop_clicked()        # Stop & reset
│
├── SLAMController(Backend)       # Main controller (lines 290-975)
│   ├── update()                  # Control loop
│   ├── _generate_*_route()       # 5 trajectory generators
│   ├── _update_waypoints()       # Redraw trajectory
│   ├── _save_camera_image()      # Capture & save images
│   └── _draw_inspection_route()  # Visualize waypoints
│
└── PegasusApp                    # Simulation setup (lines 978-1167)
    ├── __init__()                # Initialize world & drone
    ├── run()                     # Main loop (paused until START)
    └── _create_camera_viewport() # SLAM camera view
```

## SLAM Accuracy

Typical performance (U-Shape pattern):
```
Average Error:    0.012 m  (1.2 cm)
Std Deviation:    0.014 m
Median Error:     0.005 m  (0.5 cm)
Max Error:        0.070 m  (7.0 cm)
```

## Configuration

### Trajectory Parameters
```python
# Modify in SLAMController.__init__()
self.inspection_altitude = 3.0        # Flight altitude (m)
self.waypoint_threshold = 1.5         # Proximity threshold (m)
self.camera_capture_interval = 0.0    # Capture at waypoints
```

### SLAM Settings
```python
# Modify in SimpleSLAM.__init__()
self.use_simplified_slam = True       # Stable exponential filter
self.drift_correction_interval = 1.0  # Correction frequency (s)
self.alpha = 0.3                      # Filter smoothing factor
```

### Camera Configuration
```python
# Modify in PegasusApp.__init__()
camera_config = {
    "update_rate": 30.0,
    "resolution": (1280, 720),
    "position": [0.0, -2.0, 0.3],     # Front-mounted
    "orientation": [0, 0, 0],          # Forward-facing
    "horizontal_aperture": 30.0,       # Wide FOV
    "focal_length": 8.0                # Wide-angle lens
}
```

## Output

### Image Files
```
examples/inspection_images_20251130_164134/
├── waypoint_000_x0.0_y0.0_z3.0.png
├── waypoint_001_x0.0_y-2.0_z3.0.png
├── waypoint_002_x0.0_y-2.0_z4.5.png
...
└── waypoint_015_x0.0_y0.0_z3.0.png
```

### Console Logs
```
IMAGE CAPTURED #1
   Waypoint: 1/16
   Target Position: (0.0, -2.0, 3.0)
   SLAM Position:   (0.0, -2.01, 2.99)
   ✓ Image saved to: inspection_images_20251130_164134/waypoint_001_x0.0_y-2.0_z3.0.png
```

### Final Statistics
```
================================================================================
Drone 0: Inspection Completed
================================================================================
  Images Captured: 16/16
  Images Saved To: /home/user/PegasusSimulator/examples/inspection_images_20251130_164134
  Waypoints Visited: 15/16

  SLAM Accuracy Metrics:
    Average Error:  0.0123 m
    Std Deviation:  0.0138 m
    Median Error:   0.0053 m
    Min Error:      0.0001 m
    Max Error:      0.0695 m
    Total Samples:  4096

  SLAM Statistics:
    Total Updates: 4096
    Position History: 0 poses
    Drift Corrections: 0
================================================================================
```

### Visual Results

Example inspection results with captured images and SLAM accuracy metrics:

<p align="center">
  <img src="./resources/ImageReport.jpeg" alt="Inspection Results">
</p>

## Customization

### Add New Trajectory Pattern

1. **Create generator method** in `SLAMController`:
```python
def _generate_custom_route(self, base_altitude):
    waypoints = []
    # Your custom waypoint logic
    waypoints.append(np.array([x, y, z]))
    return waypoints
```

2. **Add to pattern selector**:
```python
# In _generate_warehouse_inspection_route()
pattern_map = {
    "u_shape": self._generate_u_shape_route,
    "custom": self._generate_custom_route,  # Add here
    ...
}
```

3. **Add UI button** in `InspectionControlUI._build_ui()`:
```python
patterns = [
    ("custom", "Custom Pattern", "~20 pts, 3min"),  # Add here
    ...
]
```

## Troubleshooting

### UI not visible
- Check window position (may be off-screen)
- Resize Isaac Sim window
- Look for "Warehouse Inspection Control" in Window menu

### Images not saving
- Check write permissions in `examples/` folder
- Verify camera initialization (check console logs)
- Ensure waypoint proximity threshold is reached

### SLAM drift too high
- Enable simplified SLAM: `self.use_simplified_slam = True`
- Reduce alpha (more smoothing): `self.alpha = 0.2`
- Increase drift correction frequency

### Simulation crashes on reset
- Use STOP button instead (safer)
- Restart simulation if needed
- Check console for specific error messages

## Project Structure

```
warehouse-uav-slam/
├── warehouse_inspection_slam.py   # Main inspection script
├── README.md                       # This file
└── resources/                      # Screenshots and demos
    ├── UI                          # Control panel interface
    ├── AppExecution                # Running simulation
    └── ImageReport.jpeg            # Inspection results
```

## License

MIT License - see LICENSE file for details

## Author

Warehouse Inspection SLAM Demo for Pegasus Simulator

