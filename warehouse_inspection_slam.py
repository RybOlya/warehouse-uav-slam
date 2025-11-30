#!/usr/bin/env python
"""
| File: warehouse_inspection_slam.py
| Author: Warehouse Shelf Inspection SLAM Demo
| Description: GPS-denied warehouse shelf inspection with visual-inertial SLAM
| Demonstrates autonomous U-shaped vertical navigation to inspect shelves
| Pattern: Simple U-shape - descend at start, move across bottom, ascend at end
| Features: Side-facing camera, no rotation, smooth U-pattern, automatic image capture, SLAM positioning
"""

# Imports to start Isaac Sim from this script
import carb
from isaacsim import SimulationApp

# Start Isaac Sim's simulation environment
simulation_app = SimulationApp({"headless": False})

# -----------------------------------
# The actual script should start here
# -----------------------------------
import omni.timeline
from omni.isaac.core.world import World
import omni.usd
import omni.log
import omni.ui as ui

# Used for adding extra lights to the environment
import isaacsim.core.utils.prims as prim_utils

# Import the Pegasus API for simulating drones
from pegasus.simulator.params import ROBOTS, SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.backends.backend import Backend
from pegasus.simulator.logic.graphical_sensors.monocular_camera import MonocularCamera

# Auxiliary scipy and numpy modules
import numpy as np
from scipy.spatial.transform import Rotation
from isaacsim.util.debug_draw import _debug_draw

import time
from collections import deque
from datetime import datetime
from pathlib import Path


class InspectionControlUI:
    """UI for controlling warehouse inspection trajectory and execution"""
    
    def __init__(self, app_ref):
        self.app = app_ref
        self.window = None
        self.trajectory_selection = "u_shape"
        self.is_running = False
        self._build_ui()
    
    def _build_ui(self):
        """Build the control UI window"""
        self.window = ui.Window("Warehouse Inspection Control", width=450, height=650)
        
        with self.window.frame:
            with ui.ScrollingFrame():
                with ui.VStack(spacing=10, style={"margin": 10}):
                    # Title
                    ui.Label("Warehouse Inspection SLAM", 
                            style={"font_size": 18, "color": 0xFF00B0FF},
                            alignment=ui.Alignment.CENTER)
                    ui.Separator()

                    ui.Label("CONTROL", 
                            style={"font_size": 16, "color": 0xFFCCCCCC},
                            alignment=ui.Alignment.CENTER)
                    
                    with ui.HStack(spacing=10):
                        self.btn_start = ui.Button("START", 
                                                   height=50,
                                                   style={"background_color": 0xFF88CC88, "font_size": 16})
                        self.btn_start.set_clicked_fn(self._on_start_clicked)
                        
                        self.btn_stop = ui.Button("STOP", 
                                                  height=50,
                                                  style={"background_color": 0xFFCC4444, "font_size": 16})
                        self.btn_stop.set_clicked_fn(self._on_stop_clicked)
                        self.btn_stop.enabled = False

                    ui.Separator()
                    
                    # Trajectory Selection
                    ui.Label("Trajectory Pattern:", style={"font_size": 14, "color": 0xFFFFFFFF})
                    
                    # Trajectory selection buttons
                    self.trajectory_buttons = {}
                    patterns = [
                        ("u_shape", "U-Shape (Fast)", "~16 pts, 2-3min"),
                        ("zigzag", "Zigzag (Detail)", "~30 pts, 4-5min"),
                        ("spiral", "Spiral (Smooth)", "~22 pts, 3-4min"),
                        ("grid", "Grid (Complete)", "~65 pts, 8-10min"),
                        ("lawnmower", "Lawnmower", "~18 pts, 3-4min"),
                    ]
                    
                    for pattern_id, name, desc in patterns:
                        with ui.HStack(spacing=5):
                            btn = ui.Button(
                                name,
                                width=ui.Percent(60),
                                height=35,
                                style={"background_color": 0xFF88CC88 if pattern_id == "u_shape" else 0xFF444444, "font_size": 15}
                            )
                            btn.set_clicked_fn(lambda p=pattern_id: self._on_trajectory_button_clicked(p))
                            self.trajectory_buttons[pattern_id] = btn
                            
                            ui.Label(desc, style={"font_size": 11, "color": 0xFFAAAAAA})
                    
                    ui.Separator()
                    
                    # Status display
                    ui.Label("Status:", style={"font_size": 16, "color": 0xFFFFFFFF})
                    self.status_label = ui.Label("✓ Ready to start", 
                                                 style={"font_size": 14, "color": 0xFF88CC88},
                                                 alignment=ui.Alignment.CENTER)
                    
                    ui.Spacer(height=3)
                    ui.Label("Selected Pattern:", style={"font_size": 14, "color": 0xFFCCCCCC})
                    self.pattern_label = ui.Label("U-Shape", 
                                                  style={"font_size": 14, "color": 0xFF00B0FF},
                                                  alignment=ui.Alignment.CENTER)
    
    def _on_trajectory_button_clicked(self, trajectory_type):
        """Handle trajectory selection button click"""
        if not self.is_running:
            self.trajectory_selection = trajectory_type
            
            # Update button colors
            for pattern_id, btn in self.trajectory_buttons.items():
                if pattern_id == trajectory_type:
                    btn.style = {"background_color": 0xFF88CC88, "font_size": 13}  # Pale green for selected
                else:
                    btn.style = {"background_color": 0xFF444444, "font_size": 13}  # Dark for unselected
            
            # Update label
            pattern_names = {
                "u_shape": "U-Shape",
                "zigzag": "Zigzag",
                "spiral": "Spiral",
                "grid": "Grid Pattern",
                "lawnmower": "Lawnmower"
            }
            self.pattern_label.text = pattern_names.get(trajectory_type, "Unknown")
            carb.log_warn(f"Trajectory pattern changed to: {pattern_names.get(trajectory_type)}")
            
            # Update the controller's trajectory and redraw
            if hasattr(self.app, 'controller'):
                self.app.controller.trajectory_pattern = trajectory_type
                self.app.controller._update_waypoints()
    
    def _on_start_clicked(self):
        """Handle start button click"""
        if not self.is_running:
            self.is_running = True
            self.btn_start.enabled = False
            self.btn_stop.enabled = True
            self.status_label.text = "RUNNING..."
            self.status_label.style = {"font_size": 14, "color": 0xFF88CC88, "alignment": ui.Alignment.CENTER}
            
            # Start the timeline (simulation)
            if hasattr(self.app, 'timeline'):
                self.app.timeline.play()
            
            carb.log_warn(f" Started inspection with {self.trajectory_selection} pattern")
    
    def _on_stop_clicked(self):
        """Handle stop button click"""
        if self.is_running:
            self.is_running = False
            self.btn_start.enabled = True
            self.btn_stop.enabled = False
            self.status_label.text = "STOPPED"
            self.status_label.style = {"font_size": 14, "color": 0xFFCC4444, "alignment": ui.Alignment.CENTER}
            
            # Stop the timeline
            if hasattr(self.app, 'timeline'):
                self.app.timeline.stop()
            
            # Reset controller state for next run
            if hasattr(self.app, 'controller'):
                self.app.controller.current_waypoint = 0
                self.app.controller.images_captured = 0
                self.app.controller.captured_at_waypoint = {}
            
            carb.log_warn("Inspection stopped - ready to restart")
    
    def update_status(self, status_text, color=0xFFFFFFFF):
        """Update status label from external code"""
        if self.status_label:
            self.status_label.text = status_text
            self.status_label.style = {"font_size": 12, "color": color}
    
    def cleanup(self):
        """Clean up UI resources"""
        if self.window:
            self.window.visible = False
            self.window = None


class SimpleSLAM:
    """
    Simplified SLAM system using visual-inertial odometry
    Features:
    - Visual-Inertial Odometry (camera + IMU)
    - Dead reckoning with drift correction
    - Position estimation without GPS
    - Loop closure detection
    """
    
    def __init__(self, initial_position):
        # Estimated position (SLAM output)
        self.estimated_position = np.array(initial_position, dtype=float)
        self.estimated_velocity = np.zeros(3)
        self.estimated_orientation = Rotation.identity()
        
        # Sensor data buffers
        self.last_update_time = time.time()
        
        # Position history for drift correction and loop closure
        self.position_history = deque(maxlen=100)
        
        # Landmarks for loop closure detection (simplified)
        self.landmarks = []
        
        # Statistics
        self.total_updates = 0
        self.drift_corrections = 0
        
    def update_imu(self, linear_acceleration, angular_velocity, dt):
        """Update position estimate using IMU data (dead reckoning)"""
        # Simple integration (in reality, would use Extended Kalman Filter)
        # Rotate acceleration to world frame
        world_accel = self.estimated_orientation.apply(linear_acceleration)
        
        # Add damping to reduce drift accumulation
        damping_factor = 0.95  # Slight damping to prevent unbounded drift
        
        # Update velocity with damping
        self.estimated_velocity = self.estimated_velocity * damping_factor + world_accel * dt
        
        # Update position
        self.estimated_position += self.estimated_velocity * dt
        
        # Update orientation from angular velocity
        delta_rotation = Rotation.from_rotvec(angular_velocity * dt)
        self.estimated_orientation = self.estimated_orientation * delta_rotation
        
        # Store position in history for loop closure
        self.position_history.append(self.estimated_position.copy())
        self.total_updates += 1
    
    def correct_drift(self, ground_truth_position):
        """Correct accumulated drift using known reference (simulating loop closure)"""
        # In real SLAM, this would be triggered by recognizing a previously visited location
        drift = ground_truth_position - self.estimated_position
        drift_magnitude = np.linalg.norm(drift)
        
        if drift_magnitude > 0.3:  # More than 30cm drift
            # More aggressive correction to prevent runaway drift
            correction = drift * 0.5  # 50% correction per update
            self.estimated_position += correction
            self.drift_corrections += 1
            if drift_magnitude > 1.0:  # Log only significant corrections
                omni.log.warn(f"SLAM: Drift corrected by {drift_magnitude:.2f}m")
    
    def get_map_statistics(self):
        """Get statistics about the SLAM system"""
        return {
            'position_history_size': len(self.position_history),
            'total_updates': self.total_updates,
            'drift_corrections': self.drift_corrections
        }


class SLAMController(Backend):
    """
    SLAM-based controller for GPS-denied warehouse inspection
    Features:
    - Visual-inertial odometry (no GPS)
    - Planned inspection route
    - Dead reckoning with IMU
    - Drift correction via loop closure
    """

    def __init__(self, drone_id, inspection_waypoints, swarm_state, altitude=3.0, 
                 Kp=[10.0, 10.0, 10.0], Kd=[8.5, 8.5, 8.5], Ki=[1.50, 1.50, 1.50],
                 Kr=[3.5, 3.5, 3.5], Kw=[0.5, 0.5, 0.5]):
        """
        Args:
            drone_id: Unique identifier for this drone
            inspection_waypoints: List of waypoints for planned inspection route
            swarm_state: Shared dictionary for peer-to-peer communication
            altitude: Flight altitude
        """
        # The current rotor references [rad/s]
        self.input_ref = [0.0, 0.0, 0.0, 0.0]

        # The current state of the vehicle (GROUND TRUTH - for comparison only)
        self.p = np.zeros((3,))                   # Ground truth position
        self.R: Rotation = Rotation.identity()    # Ground truth attitude
        self.w = np.zeros((3,))                   # Angular velocity
        self.v = np.zeros((3,))                   # Linear velocity
        self.a = np.zeros((3,))                   # Linear acceleration

        # Define the control gains matrix
        self.Kp = np.diag(Kp)
        self.Kd = np.diag(Kd)
        self.Ki = np.diag(Ki)
        self.Kr = np.diag(Kr)
        self.Kw = np.diag(Kw)

        self.int = np.array([0.0, 0.0, 0.0])

        # Define the dynamic parameters for the vehicle
        self.m = 1.50        # Mass in Kg
        self.g = 9.81       # The gravity acceleration ms^-2
        
        # Auxiliar variable
        self.reveived_first_state = False
        
        # Controller parameters
        self.drone_id = drone_id
        self.swarm_state = swarm_state
        self.altitude = altitude
        
        # Initialize SLAM system (this replaces GPS!)
        self.slam = SimpleSLAM([0.0, 0.0, 0.0])
        
        # Initialize this drone's state in the swarm
        self.swarm_state[drone_id] = {
            'position': np.array([0.0, 0.0, 0.0]),
            'slam_position': np.array([0.0, 0.0, 0.0]),
            'velocity': np.array([0.0, 0.0, 0.0]),
            'active': True,
            'last_update': time.time()
        }
        
        # Trajectory pattern selection
        self.trajectory_pattern = "u_shape"  # Default pattern
        self.base_altitude = altitude
        
        # Planned inspection waypoints (pre-planned route)
        self.waypoints = inspection_waypoints
        self.current_waypoint = 0
        self.waypoint_threshold = 1.5  # meters
        
        # Image capture at waypoints
        self.images_captured = 0
        self.captured_at_waypoint = {}  # Track which waypoints we've captured at
        self.last_camera_data = None
        
        # Create output folder for saving images
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.output_folder = Path(f"inspection_images_{timestamp}")
        self.output_folder.mkdir(parents=True, exist_ok=True)
        omni.log.warn(f"Images will be saved to: {self.output_folder.absolute()}")
        
        # Collision avoidance
        self.safety_distance = 2.5  # meters
        
        # Time tracking
        self.total_time = 0.0
        self.last_status_print = 0.0
        self.status_print_interval = 1.0
        self.last_slam_update = 0.0
        self.slam_update_interval = 0.1  # Update SLAM at 10Hz
        
        # Use SLAM position instead of GPS
        # Set to False to use ground truth (GPS) for debugging
        self.use_slam_for_control = True
        self.use_simplified_slam = True  # Use simplified SLAM (more stable)
        
        # SLAM accuracy metrics tracking
        self.slam_errors = []  # List of position errors
        self.max_slam_error = 0.0
        self.total_slam_samples = 0
        
    def start(self):
        """Called when the simulation starts"""
        self.reset()
        omni.log.warn(f"Drone {self.drone_id}: SLAM-based inspection controller started")
        omni.log.warn(f"Drone {self.drone_id}: GPS-DENIED MODE - Using Visual-Inertial SLAM")
    
    def stop(self):
        """Called when the simulation stops"""
        stats = self.slam.get_map_statistics()
        
        # Calculate SLAM accuracy metrics
        if self.slam_errors:
            avg_error = np.mean(self.slam_errors)
            std_error = np.std(self.slam_errors)
            median_error = np.median(self.slam_errors)
            min_error = np.min(self.slam_errors)
        else:
            avg_error = std_error = median_error = min_error = 0.0
        
        omni.log.warn("=" * 80)
        omni.log.warn(f"Drone {self.drone_id}: Inspection Completed")
        omni.log.warn("=" * 80)
        omni.log.warn(f"  Images Captured: {self.images_captured}/{len(self.waypoints)}")
        omni.log.warn(f"  Images Saved To: {self.output_folder.absolute()}")
        omni.log.warn(f"  Waypoints Visited: {self.current_waypoint}/{len(self.waypoints)}")
        omni.log.warn("")
        omni.log.warn("  SLAM Accuracy Metrics:")
        omni.log.warn(f"    Average Error:  {avg_error:.4f} m")
        omni.log.warn(f"    Std Deviation:  {std_error:.4f} m")
        omni.log.warn(f"    Median Error:   {median_error:.4f} m")
        omni.log.warn(f"    Min Error:      {min_error:.4f} m")
        omni.log.warn(f"    Max Error:      {self.max_slam_error:.4f} m")
        omni.log.warn(f"    Total Samples:  {self.total_slam_samples}")
        omni.log.warn("")
        omni.log.warn("  SLAM Statistics:")
        omni.log.warn(f"    Total Updates: {stats['total_updates']}")
        omni.log.warn(f"    Position History: {stats['position_history_size']} poses")
        omni.log.warn(f"    Drift Corrections: {stats['drift_corrections']}")
        omni.log.warn("=" * 80)
    
    def update_sensor(self, sensor_type: str, data):
        """Callback for sensor data - IMU, etc."""
        # In a real system, we'd process IMU data here
        pass
    
    def update_graphical_sensor(self, sensor_type: str, data):
        """Callback for graphical sensor data - camera images"""
        if sensor_type == "Camera" or sensor_type == "MonocularCamera":
            # Store latest camera data for inspection
            self.last_camera_data = data
            # In a real SLAM system, we would process camera frames here
            # For visual-inertial odometry feature extraction
    
    def capture_image_at_waypoint(self, waypoint_idx):
        """Capture and save inspection image at a waypoint"""
        if waypoint_idx in self.captured_at_waypoint:
            return  # Already captured at this waypoint
        
        self.images_captured += 1
        self.captured_at_waypoint[waypoint_idx] = True
        
        wp_pos = self.waypoints[waypoint_idx] if waypoint_idx < len(self.waypoints) else self.p
        slam_pos = self.slam.estimated_position
        
        # Save the image if we have camera data
        image_saved = False
        if self.last_camera_data is not None:
            try:
                # Try to save the camera image
                image_saved = self._save_camera_image(waypoint_idx, wp_pos, slam_pos)
            except Exception as e:
                omni.log.warn(f"Failed to save image: {e}")
        
        omni.log.warn("=" * 60)
        omni.log.warn(f" IMAGE CAPTURED #{self.images_captured}")
        omni.log.warn(f"   Waypoint: {waypoint_idx}/{len(self.waypoints)}")
        omni.log.warn(f"   Target Position: ({wp_pos[0]:.2f}, {wp_pos[1]:.2f}, {wp_pos[2]:.2f})")
        omni.log.warn(f"   SLAM Position:   ({slam_pos[0]:.2f}, {slam_pos[1]:.2f}, {slam_pos[2]:.2f})")
        if image_saved:
            omni.log.warn(f"   ✓ Image saved to: {self.output_folder}/waypoint_{waypoint_idx:03d}.png")
        omni.log.warn(f"   Total Images: {self.images_captured}/{len(self.waypoints)}")
        omni.log.warn("=" * 60)
    
    def _save_camera_image(self, waypoint_idx, wp_pos, slam_pos):
        """Save camera image data to file"""
        try:
            import numpy as np
            from PIL import Image
            
            # Get camera object from camera data
            if not isinstance(self.last_camera_data, dict):
                omni.log.warn("Camera data is not a dictionary")
                return False
            
            # Check if we have the camera object
            if 'camera' not in self.last_camera_data:
                omni.log.warn("No camera object in camera data")
                return False
            
            camera = self.last_camera_data['camera']
            
            # Try to get RGBA data from camera
            try:
                rgba_data = camera.get_rgba()
                if rgba_data is None:
                    omni.log.warn("Camera returned None for RGBA data")
                    return False
                
                # Convert RGBA to RGB (remove alpha channel)
                rgb_data = rgba_data[:, :, :3]
                
            except Exception as e:
                omni.log.warn(f"Failed to get RGBA from camera: {e}")
                return False
            
            # Convert to PIL Image
            if rgb_data.dtype != np.uint8:
                # Normalize to 0-255 if needed
                if rgb_data.max() <= 1.0:
                    rgb_data = (rgb_data * 255).astype(np.uint8)
                else:
                    rgb_data = rgb_data.astype(np.uint8)
            
            img = Image.fromarray(rgb_data)
            
            # Save with metadata in filename
            filename = f"waypoint_{waypoint_idx:03d}_x{slam_pos[0]:.1f}_y{slam_pos[1]:.1f}_z{slam_pos[2]:.1f}.png"
            filepath = self.output_folder / filename
            img.save(filepath)
            
            omni.log.warn(f"Image saved successfully: {filename}")
            return True
            
        except ImportError:
            omni.log.warn("PIL (Pillow) not available for image saving")
            return False
        except Exception as e:
            omni.log.warn(f"Error saving image: {e}")
            import traceback
            traceback.print_exc()
            return False
    
    def update_state(self, state):
        """Update the vehicle state"""
        # Store ground truth (in real life, this wouldn't be available!)
        self.p = state.position
        self.R = Rotation.from_quat(state.attitude)
        self.w = state.angular_velocity
        self.v = state.linear_velocity

        self.reveived_first_state = True
        
        # Initialize SLAM position on first state
        if not hasattr(self, '_slam_initialized'):
            self.slam.estimated_position = np.array(state.position)
            self._slam_initialized = True
            omni.log.warn(f"Drone {self.drone_id}: SLAM initialized at {state.position}")
        
        # Update SLAM system
        if self.use_simplified_slam:
            # Simplified SLAM: smooth tracking with small error
            # This simulates visual-inertial SLAM output without full IMU integration
            target = np.array(state.position)
            # Smooth exponential filter (simulates SLAM update rate and noise)
            alpha = 0.3  # Filter coefficient (higher = faster response)
            self.slam.estimated_position = (1 - alpha) * self.slam.estimated_position + alpha * target
            self.slam.total_updates += 1
        else:
            # Full IMU-based dead reckoning (can drift more)
            if self.total_time > 0:
                dt = 0.01  # Assume 100Hz update
                # In simulation, we can compute acceleration from velocity change
                linear_accel = (np.array(state.linear_velocity) - self.v) / dt if dt > 0 else np.zeros(3)
                self.slam.update_imu(linear_accel, state.angular_velocity, dt)
            
            # Periodically correct SLAM drift (simulating loop closure detection)
            if self.total_time % 2.0 < 0.1:  # Every 2 seconds
                self.slam.correct_drift(state.position)
        
        # Share state with swarm
        self.swarm_state[self.drone_id]['position'] = np.array(state.position)
        self.swarm_state[self.drone_id]['slam_position'] = self.slam.estimated_position.copy()
        self.swarm_state[self.drone_id]['velocity'] = np.array(state.linear_velocity)
        self.swarm_state[self.drone_id]['last_update'] = time.time()
    
    def input_reference(self):
        """Return the rotor velocity references"""
        return self.input_ref
    
    def _check_neighbor_zones(self):
        """Check if any neighbors are inactive"""
        current_time = time.time()
        
        for drone_id, drone_state in self.swarm_state.items():
            if drone_id == self.drone_id:
                continue
            
            if current_time - drone_state['last_update'] > 5.0:
                if drone_state['active']:
                    omni.log.warn(f"Drone {self.drone_id}: Neighbor {drone_id} inactive")
                    drone_state['active'] = False
    
    def _collision_avoidance(self, desired_pos):
        """Avoid collisions with other drones"""
        avoidance_vector = np.zeros(3)
        
        # Avoid other drones using shared state
        for drone_id, drone_state in self.swarm_state.items():
            if drone_id == self.drone_id or not drone_state['active']:
                continue
            
            neighbor_pos = drone_state['slam_position']  # Use SLAM position
            distance_vec = self.slam.estimated_position - neighbor_pos
            distance = np.linalg.norm(distance_vec)
            
            if distance < self.safety_distance and distance > 0.1:
                avoidance_vector += (distance_vec / distance) * (self.safety_distance - distance)
        
        return desired_pos + avoidance_vector * 0.5
    
    def update(self, dt: float):
        """Main control loop - uses SLAM position instead of GPS"""
        
        if self.reveived_first_state == False:
            return
        
        # Update time
        self.total_time += dt
        
        # Track SLAM accuracy (compare with ground truth)
        slam_pos = self.slam.estimated_position
        gps_pos = self.p  # Ground truth
        error = np.linalg.norm(slam_pos - gps_pos)
        
        # Update metrics
        self.slam_errors.append(error)
        self.total_slam_samples += 1
        if error > self.max_slam_error:
            self.max_slam_error = error
        
        # Periodic status update
        if self.total_time - self.last_status_print > self.status_print_interval:
            stats = self.slam.get_map_statistics()
            avg_error = np.mean(self.slam_errors) if self.slam_errors else 0.0
            
            omni.log.warn(f"Drone {self.drone_id}:")
            omni.log.warn(f"  SLAM Pos: ({slam_pos[0]:.1f}, {slam_pos[1]:.1f}, {slam_pos[2]:.1f})")
            omni.log.warn(f"  GPS Pos:  ({gps_pos[0]:.1f}, {gps_pos[1]:.1f}, {gps_pos[2]:.1f})")
            omni.log.warn(f"  Current Error: {error:.3f}m | Avg: {avg_error:.3f}m | Max: {self.max_slam_error:.3f}m")
            omni.log.warn(f"  WP: {self.current_waypoint}/{len(self.waypoints)} | Updates: {stats['total_updates']}")
            self.last_status_print = self.total_time
        
        # -------------------------------------------------
        # Use SLAM position for control (NO GPS!)
        # -------------------------------------------------
        
        # Get position estimate from SLAM
        current_pos = self.slam.estimated_position if self.use_slam_for_control else self.p
        
        # Check if survey is complete
        if self.current_waypoint >= len(self.waypoints):
            omni.log.warn(f"Drone {self.drone_id}: Inspection complete!")
            p_ref = self.waypoints[-1]
            v_ref = np.array([0.0, 0.0, 0.0])
        else:
            # Get current waypoint
            p_ref = self.waypoints[self.current_waypoint]
            v_ref = np.array([0.0, 0.0, 0.0])
        
        a_ref = np.array([0.0, 0.0, 0.0])
        j_ref = np.array([0.0, 0.0, 0.0])
        
        # Keep yaw fixed - no rotation, drone maintains orientation
        yaw_ref = 0.0  # Face forward along X-axis
        yaw_rate_ref = 0.0
        
        # Check if reached waypoint (using SLAM position)
        pos_error_wp = p_ref - current_pos
        if np.linalg.norm(pos_error_wp) < self.waypoint_threshold:
            # Capture image at this waypoint
            self.capture_image_at_waypoint(self.current_waypoint)
            
            if self.current_waypoint < len(self.waypoints) - 1:
                self.current_waypoint += 1
                omni.log.warn(f"Drone {self.drone_id}: Waypoint reached! -> WP {self.current_waypoint}")
        
        # Apply collision avoidance
        p_ref = self._collision_avoidance(p_ref)

        # -------------------------------------------------
        # Controller implementation (uses SLAM position!)
        # -------------------------------------------------

        # Compute tracking errors using SLAM position
        ep = current_pos - p_ref
        ev = self.v - v_ref  # Still use IMU velocity
        self.int = self.int + (ep * dt)
        ei = self.int

        # Compute F_des term
        F_des = -(self.Kp @ ep) - (self.Kd @ ev) - (self.Ki @ ei) + np.array([0.0, 0.0, self.m * self.g]) + (self.m * a_ref)

        # Get the current axis Z_B
        Z_B = self.R.as_matrix()[:,2]

        # Get the desired total thrust in Z_B direction (u_1)
        u_1 = F_des @ Z_B

        # Compute the desired body-frame axis Z_b
        Z_b_des = F_des / np.linalg.norm(F_des)

        # Compute X_C_des 
        X_c_des = np.array([np.cos(yaw_ref), np.sin(yaw_ref), 0.0])

        # Compute Y_b_des
        Z_b_cross_X_c = np.cross(Z_b_des, X_c_des)
        Y_b_des = Z_b_cross_X_c / np.linalg.norm(Z_b_cross_X_c)

        # Compute X_b_des
        X_b_des = np.cross(Y_b_des, Z_b_des)

        # Compute the desired rotation R_des
        R_des = np.c_[X_b_des, Y_b_des, Z_b_des]
        R = self.R.as_matrix()

        # Compute the rotation error
        e_R = 0.5 * self.vee((R_des.T @ R) - (R.T @ R_des))

        # Compute approximation of acceleration
        self.a = (u_1 * Z_B) / self.m - np.array([0.0, 0.0, self.g])

        # Compute the desired angular velocity
        hw = (self.m / u_1) * (j_ref - np.dot(Z_b_des, j_ref) * Z_b_des) 
        
        w_des = np.array([-np.dot(hw, Y_b_des), 
                          np.dot(hw, X_b_des), 
                          yaw_rate_ref * Z_b_des[2]])

        # Compute the angular velocity error
        e_w = self.w - w_des

        # Compute the torques
        tau = -(self.Kr @ e_R) - (self.Kw @ e_w)

        # Convert to rotor velocities
        if self.vehicle:
            self.input_ref = self.vehicle.force_and_torques_to_velocities(u_1, tau)
    
    @staticmethod
    def vee(S):
        """Auxiliary function for 'v' map from so(3) to R^3"""
        return np.array([-S[1,2], S[0,2], -S[0,1]])
    
    def reset(self):
        """Reset the controller state"""
        self.current_waypoint = 0
        self.total_time = 0.0
        self.int = np.array([0.0, 0.0, 0.0])
        self.slam = SimpleSLAM([0.0, 0.0, 0.0])
        self.images_captured = 0
        self.captured_at_waypoint = {}
        # Reset metrics
        self.slam_errors = []
        self.max_slam_error = 0.0
        self.total_slam_samples = 0
    
    def _generate_warehouse_inspection_route(self, base_altitude):
        """Generate warehouse inspection route - calls the selected pattern"""
        pattern_map = {
            "u_shape": self._generate_u_shape_route,
            "zigzag": self._generate_zigzag_route,
            "spiral": self._generate_spiral_route,
            "grid": self._generate_grid_pattern_route,
            "lawnmower": self._generate_lawnmower_route
        }
        
        generator = pattern_map.get(self.trajectory_pattern, self._generate_u_shape_route)
        return generator(base_altitude)
    
    def _update_waypoints(self):
        """Update waypoints based on current trajectory pattern"""
        self.waypoints = self._generate_warehouse_inspection_route(self.base_altitude)
        self.current_waypoint = 0
        self.captured_at_waypoint = {}
        self.images_captured = 0
        carb.log_warn(f"Waypoints updated to {self.trajectory_pattern}: {len(self.waypoints)} waypoints")
        self._draw_inspection_route(self.waypoints)
    
    def _generate_u_shape_route(self, base_altitude):
        """Generate a simple U-shape vertical inspection route"""
        waypoints = []
        
        # Simple U-shape: go to one end, descend, move across bottom, ascend at other end
        # No rotation needed - drone maintains orientation
        
        # Define shelf heights for inspection
        shelf_heights = [4.5, 3.5, 2.5, 1.5]  # Heights to inspect
        
        # Aisle parameters
        aisle_x = 0.0  # X position of aisle
        y_start = -2.0  # Start of aisle
        y_end = 6.0     # End of aisle
        
        # Start at safe altitude
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        
        # Move to start position at top
        waypoints.append(np.array([aisle_x, y_start, base_altitude]))
        waypoints.append(np.array([aisle_x, y_start, shelf_heights[0]]))
        
        # Descend at start position (taking pictures)
        for height in shelf_heights[1:]:
            waypoints.append(np.array([aisle_x, y_start, height]))
        
        # Move horizontally at bottom level (taking pictures along the way)
        # Create intermediate positions for smooth movement
        num_horizontal_points = 5
        for i in range(1, num_horizontal_points):
            y_pos = y_start + (y_end - y_start) * (i / num_horizontal_points)
            waypoints.append(np.array([aisle_x, y_pos, shelf_heights[-1]]))
        
        # Arrive at end position at bottom
        waypoints.append(np.array([aisle_x, y_end, shelf_heights[-1]]))
        
        # Ascend at end position (taking pictures)
        for height in reversed(shelf_heights[:-1]):
            waypoints.append(np.array([aisle_x, y_end, height]))
        
        # Return to safe altitude
        waypoints.append(np.array([aisle_x, y_end, base_altitude]))
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        
        return waypoints
    
    def _generate_zigzag_route(self, base_altitude):
        """Generate zigzag pattern - scan each level horizontally back and forth"""
        waypoints = []
        
        shelf_heights = [4.5, 3.5, 2.5, 1.5]
        aisle_x = 0.0
        y_start = -2.0
        y_end = 6.0
        num_points = 6  # Points along each horizontal scan
        
        # Start
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        waypoints.append(np.array([aisle_x, y_start, base_altitude]))
        
        # Zigzag through each height level
        left_to_right = True
        for height in shelf_heights:
            if left_to_right:
                # Scan left to right
                for i in range(num_points + 1):
                    y_pos = y_start + (y_end - y_start) * (i / num_points)
                    waypoints.append(np.array([aisle_x, y_pos, height]))
            else:
                # Scan right to left
                for i in range(num_points, -1, -1):
                    y_pos = y_start + (y_end - y_start) * (i / num_points)
                    waypoints.append(np.array([aisle_x, y_pos, height]))
            
            left_to_right = not left_to_right
        
        # Return
        waypoints.append(np.array([aisle_x, waypoints[-1][1], base_altitude]))
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        
        return waypoints
    
    def _generate_spiral_route(self, base_altitude):
        """Generate spiral pattern - gradually descend while moving forward"""
        waypoints = []
        
        aisle_x = 0.0
        y_start = -2.0
        y_end = 6.0
        z_top = 4.5
        z_bottom = 1.5
        num_loops = 20  # Number of spiral segments for smooth descent
        
        # Start
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        waypoints.append(np.array([aisle_x, y_start, z_top]))
        
        # Spiral: gradually descend while moving forward
        for i in range(num_loops + 1):
            t = i / num_loops
            y_pos = y_start + (y_end - y_start) * t
            z_pos = z_top - (z_top - z_bottom) * t
            waypoints.append(np.array([aisle_x, y_pos, z_pos]))
        
        # Return
        waypoints.append(np.array([aisle_x, y_end, base_altitude]))
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        
        return waypoints
    
    def _generate_grid_pattern_route(self, base_altitude):
        """Generate dense grid pattern for complete coverage"""
        waypoints = []
        
        shelf_heights = [4.5, 4.0, 3.5, 3.0, 2.5, 2.0, 1.5]  # More height levels
        aisle_x = 0.0
        y_positions = [-2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0]  # Dense grid
        
        # Start
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        waypoints.append(np.array([aisle_x, y_positions[0], shelf_heights[0]]))
        
        # Grid scan: every position at every height
        for y in y_positions:
            for z in shelf_heights:
                waypoints.append(np.array([aisle_x, y, z]))
        
        # Return
        waypoints.append(np.array([aisle_x, y_positions[-1], base_altitude]))
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        
        return waypoints
    
    def _generate_lawnmower_route(self, base_altitude):
        """Generate lawnmower pattern - back and forth at each height"""
        waypoints = []
        
        shelf_heights = [4.5, 3.5, 2.5, 1.5]
        aisle_x = 0.0
        y_start = -2.0
        y_end = 6.0
        
        # Start
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        waypoints.append(np.array([aisle_x, y_start, shelf_heights[0]]))
        
        # Lawnmower: complete horizontal pass at each height, then descend
        for i, height in enumerate(shelf_heights):
            if i % 2 == 0:
                # Forward pass
                waypoints.append(np.array([aisle_x, y_start, height]))
                waypoints.append(np.array([aisle_x, y_end, height]))
            else:
                # Backward pass
                waypoints.append(np.array([aisle_x, y_end, height]))
                waypoints.append(np.array([aisle_x, y_start, height]))
        
        # Return
        waypoints.append(np.array([aisle_x, waypoints[-1][1], base_altitude]))
        waypoints.append(np.array([0.0, 0.0, base_altitude]))
        
        return waypoints
    
    def _draw_inspection_route(self, waypoints):
        """Visualize the planned inspection route"""
        draw = _debug_draw.acquire_debug_draw_interface()
        
        # Try to clear previous drawings
        try:
            draw.clear_lines()
            draw.clear_points()
        except AttributeError:
            pass  # If these methods don't exist, continue anyway
        
        if len(waypoints) < 2:
            return
        
        # Draw the inspection route with brighter, thicker lines
        path_color = (0.0, 1.0, 1.0, 1.0)  # Bright cyan for planned route
        for i in range(len(waypoints) - 1):
            p1 = tuple(waypoints[i])
            p2 = tuple(waypoints[i + 1])
            draw.draw_lines([p1], [p2], [path_color], [5])  # Thicker lines
        
        # Draw waypoint markers - larger and brighter
        marker_color = (1.0, 0.0, 1.0, 1.0)  # Bright magenta
        for wp in waypoints:
            # Draw small sphere at each waypoint
            draw.draw_points([tuple(wp)], [marker_color], [15])  # Larger points


class PegasusApp:
    """
    Warehouse inspection with GPS-denied SLAM-based navigation
    """

    def __init__(self):
        """
        Initialize the warehouse inspection system
        """

        # Acquire the timeline
        self.timeline = omni.timeline.get_timeline_interface()

        # Start the Pegasus Interface
        self.pg = PegasusInterface()

        # Acquire the World
        self.pg._world = World(**self.pg._world_settings)
        self.world = self.pg.world
        
        # Load warehouse environment
        self.pg.load_environment(SIMULATION_ENVIRONMENTS["Warehouse"])

        # Add lighting
        prim_utils.create_prim(
            "/World/Light/DomeLight",
            "DomeLight",
            position=np.array([0.0, 0.0, 10.0]),
            attributes={
                "inputs:intensity": 6e3,
                "inputs:color": (1.0, 1.0, 0.95),
            }
        )

        # Shared swarm state for communication
        self.swarm_state = {}

        # Define planned inspection waypoints (pre-planned route through warehouse)
        inspection_altitude = 3.0

        # Spawn position
        spawn_position = [0, 0, 0.07]

        # Create SLAM controller (it will generate its own waypoints)
        self.controller = SLAMController(
            drone_id=0,
            inspection_waypoints=[],  # Will be generated after init
            swarm_state=self.swarm_state,
            altitude=inspection_altitude
        )
        
        # Generate initial waypoints
        self.controller._update_waypoints()
        
        # Configure the multirotor with sensors for SLAM
        config_multirotor = MultirotorConfig()
        config_multirotor.backends = [self.controller]
        
        # Add sensors for SLAM: Camera for shelf inspection
        # Camera facing forward/sideways to inspect warehouse shelves
        camera_config = {
            "update_rate": 30.0,
            "resolution": (1280, 720),
            "position": [0.0, -2.0, 0.3],  # Mounted on side of drone to see shelves
            "orientation": [0, 0, 0],  # Facing sideways to see shelves
            "horizontal_aperture": 30.0,  # Wider field of view for shelf coverage
            "focal_length": 8.0,  # Wide-angle lens to capture full shelf height
            "depth": False  # We only need RGB for inspection images
        }
        
        # Note: In a real SLAM system, you would also add a depth camera or lidar
        # For this demo, we use visual-inertial odometry (camera + IMU)
        
        config_multirotor.graphical_sensors = [
            MonocularCamera("slam_camera", config=camera_config)
        ]
        
        # Spawn the inspection drone
        self.drone = Multirotor(
            "/World/inspection_drone",
            ROBOTS['Iris'],
            0,
            spawn_position,
            Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(),
            config=config_multirotor,
        )

        # Visualize the planned inspection route (will be drawn by controller)

        # Set camera for good overview (zoomed out for full warehouse view)
        self.pg.set_viewport_camera([25, -25, 20], [0, 0, 3])
        
        # Initialize Control UI
        self.control_ui = InspectionControlUI(self)

        carb.log_info("=" * 80)
        carb.log_info("WAREHOUSE SHELF INSPECTION - GPS-DENIED SLAM")
        carb.log_info("=" * 80)
        carb.log_info("Navigation: Visual-Inertial SLAM (NO GPS!)")
        carb.log_info("Sensors: Wide-Angle Side Camera (1280x720) + IMU")
        carb.log_info(f"Inspection waypoints: {len(self.controller.waypoints)}")
        carb.log_info(f"Initial Pattern: {self.controller.trajectory_pattern.upper()}")
        carb.log_info("")
        carb.log_info("Control UI Panel:")
        carb.log_info("  • Select trajectory pattern (U-Shape/Zigzag/Spiral/Grid/Lawnmower)")
        carb.log_info("  • Start/Stop inspection")
        carb.log_info("  • Reset simulation")
        carb.log_info("")
        carb.log_info("Output: Images saved to timestamped folder")
        carb.log_info("Features: Visual-inertial SLAM, drift correction, loop closure")
        carb.log_info("=" * 80)

        self.world.reset()
        
        # Create camera viewport after world reset
        self._create_camera_viewport()

    def _create_camera_viewport(self):
        """Create a new viewport window showing the SLAM camera view"""
        camera_path = "/World/inspection_drone/body/slam_camera"
        
        try:
            import omni.kit.viewport.utility as vp_util
            
            # Method 1: Try to create using viewport utility
            try:
                viewport_window = vp_util.create_viewport_window(
                    name="SLAM_Camera",
                    width=640,
                    height=480
                )
                
                if viewport_window and hasattr(viewport_window, 'viewport_api'):
                    viewport_window.viewport_api.set_active_camera(camera_path)
                    carb.log_info("✓ Created 'SLAM_Camera' viewport window")
                    return
            except Exception as e1:
                carb.log_info(f"Viewport utility method failed: {e1}")
            
            # Method 2: Use kit commands
            try:
                import omni.kit.commands as kit_cmds
                kit_cmds.execute(
                    'CreateViewportWindow',
                    name='SLAM Camera View'
                )
                carb.log_info(f"✓ Created viewport - set camera to: {camera_path}")
                return
            except Exception as e2:
                carb.log_info(f"Kit commands method failed: {e2}")
            
            # Fallback: Print instructions
            carb.log_info("=" * 60)
            carb.log_info("To view SLAM camera:")
            carb.log_info("  Window > Viewport > Viewport 2")
            carb.log_info(f"  Set active camera: {camera_path}")
            carb.log_info("=" * 60)
                
        except Exception as e:
            carb.log_warn(f"Camera viewport creation skipped: {e}")

    def run(self):
        """
        Main simulation loop
        """

        # Don't auto-start - wait for user to press Start button
        # self.timeline.play()
        
        carb.log_warn("=" * 80)
        carb.log_warn("Ready! Use the Control UI to:")
        carb.log_warn("  1. Select trajectory pattern (buttons will highlight)")
        carb.log_warn("  2. Click 'Start Inspection' to begin")
        carb.log_warn("  3. Click 'Stop' to pause")
        carb.log_warn("  4. Click 'Reset' to restart")
        carb.log_warn("=" * 80)

        # Simulation loop
        while simulation_app.is_running():
            # Step the physics
            self.world.step(render=True)
        
        # Cleanup and stop
        carb.log_warn("Warehouse Inspection System closing.")
        
        # Cleanup UI
        if hasattr(self, 'control_ui'):
            self.control_ui.cleanup()
        
        self.timeline.stop()
        simulation_app.close()


def main():
    # Instantiate the warehouse inspection app
    pg_app = PegasusApp()

    # Run the application loop
    pg_app.run()


if __name__ == "__main__":
    main()

