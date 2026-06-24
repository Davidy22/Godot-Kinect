# Kinect Body Tracking GDExtension

This GDExtension provides access to Azure Kinect Body Tracking SDK data within Godot 4.x. It allows you to retrieve skeleton tracking data from a Kinect device or offline recording files and use it to animate skeletons in Godot.

## Prerequisites

1. **Azure Kinect SDK** - Download and install from [Microsoft's Azure Kinect SDK](https://github.com/microsoft/Azure-Kinect-Sensor-SDK)
2. **Azure Kinect Body Tracking SDK** - Download and install from [Microsoft's Azure Kinect Body Tracking SDK](https://github.com/microsoft/Azure-Kinect-Body-Tracking)
3. **CMake** - Version 3.17 or higher
4. **Python 3.4+** - Required for the build system
5. **Git** - For submodule management

## Building

### Windows

```bash
# Clone the repository
git clone <your-repo-url>
cd <repo-directory>

# Configure with CMake (adjust paths to your SDK installations)
cmake -B build ^
  -DKINEKT_AZURE_SDK_ROOT="C:/Program Files/Azure Kinect SDK v1.4.1" ^
  -DKINEKT_BODY_TRACKING_SDK_ROOT="C:/Program Files/Azure Kinect Body Tracking SDK" ^
  -DCMAKE_BUILD_TYPE=Release

# Build
cmake --build build --config Release
```

### Linux

```bash
# Clone the repository
git clone <your-repo-url>
cd <repo-directory>

# Configure with CMake (adjust paths to your SDK installations)
cmake -B build \
  -DKINEKT_AZURE_SDK_ROOT="/usr" \
  -DKINEKT_BODY_TRACKING_SDK_ROOT="/usr" \
  -DCMAKE_BUILD_TYPE=Release

# Build
cmake --build build
```

### macOS

Note: Body Tracking SDK support on macOS is limited. Check Microsoft's documentation for compatibility.

## Usage in Godot

### Basic Setup

1. Copy the compiled library from `bin/<platform>/` to your Godot project's `bin/<platform>/` folder
2. Ensure the `.gdextension` file is properly configured to point to the library
3. Restart Godot or reload the project

### GDScript Example

```gdscript
extends Node3D

@onready var skeleton_3d: Skeleton3D = $Skeleton3D
var kinect_tracker: KinectBodyTracker

# Joint name to bone index mapping (adjust based on your skeleton)
var joint_to_bone_map = {
    "PELVIS": 0,
    "SPINE_NAVEL": 1,
    "SPINE_CHEST": 2,
    "NECK": 3,
    "HEAD": 4,
    "CLAVICLE_LEFT": 5,
    "SHOULDER_LEFT": 6,
    "ELBOW_LEFT": 7,
    "WRIST_LEFT": 8,
    "HAND_LEFT": 9,
    "CLAVICLE_RIGHT": 10,
    "SHOULDER_RIGHT": 11,
    "ELBOW_RIGHT": 12,
    "WRIST_RIGHT": 13,
    "HAND_RIGHT": 14,
    "HIP_LEFT": 15,
    "KNEE_LEFT": 16,
    "ANKLE_LEFT": 17,
    "FOOT_LEFT": 18,
    "HIP_RIGHT": 19,
    "KNEE_RIGHT": 20,
    "ANKLE_RIGHT": 21,
    "FOOT_RIGHT": 22
}

func _ready():
    kinect_tracker = KinectBodyTracker.new()
    
    # Initialize with device (device_id=0, depth_mode=1=NFOV_UNBINNED, processing_mode=2=CUDA)
    if not kinect_tracker.initialize_device(0, 1, 2):
        print("Failed to initialize Kinect device")
        return
    
    print("Kinect Body Tracker initialized successfully")

func _process(_delta):
    if not kinect_tracker:
        return
    
    # Update tracker data
    if kinect_tracker.update():
        var body_count = kinect_tracker.get_body_count()
        
        if body_count > 0:
            # Get first detected body
            var body_data = kinect_tracker.get_body_data(0)
            
            # Process each joint
            for joint_dict in body_data.joints:
                var joint_name = joint_dict.joint_name
                var position = joint_dict.position  # Already converted to meters
                var orientation = joint_dict.orientation
                var confidence = joint_dict.confidence_level
                
                # Only use joints with sufficient confidence
                if confidence >= 2:  # MEDIUM confidence
                    if joint_name in joint_to_bone_map:
                        var bone_idx = joint_to_bone_map[joint_name]
                        
                        # Set bone pose (position only, or position + rotation)
                        var bone_transform = Transform3D(
                            Basis(orientation),
                            position
                        )
                        
                        skeleton_3d.set_bone_pose_position(bone_idx, bone_transform.origin)
                        skeleton_3d.set_bone_pose_rotation(bone_idx, bone_transform.basis.get_rotation_quaternion())

func _exit_tree():
    if kinect_tracker:
        kinect_tracker.shutdown()
        kinect_tracker = null
```

### Using Offline Recordings

```gdscript
func _ready():
    kinect_tracker = KinectBodyTracker.new()
    
    # Initialize with offline recording file
    if not kinect_tracker.initialize_offline("res://recordings/my_recording.mkv", 2):
        print("Failed to initialize offline recording")
        return
```

### API Reference

#### Initialization Methods

- `initialize_device(device_id: int = 0, depth_mode: int = 1, processing_mode: int = 2) -> bool`
  - Initializes tracking from a physical Kinect device
  - `device_id`: Device index (0 for first device)
  - `depth_mode`: 0=OFF, 1=NFOV_UNBINNED, 2=NFOV_2X2BINNED, 3=WFOV_2X2BINNED, 4=WFOV_UNBINNED
  - `processing_mode`: 0=GPU, 1=CPU, 2=CUDA, 3=TENSORRT, 4=DIRECTML
  - Returns true on success

- `initialize_offline(file_path: String, processing_mode: int = 2) -> bool`
  - Initializes tracking from a recorded .mkv file
  - Returns true on success

- `shutdown() -> void`
  - Releases all resources and stops tracking

#### Data Retrieval Methods

- `update() -> bool`
  - Updates tracker data (call every frame)
  - Returns true if new body data is available

- `get_body_count() -> int`
  - Returns the number of detected bodies in the current frame

- `get_body_data(body_index: int) -> Dictionary`
  - Returns complete data for a specific body
  - Contains: `id`, `joints` (array of joint dictionaries)

- `get_joint_data(body_index: int, joint_id: int) -> Dictionary`
  - Returns data for a specific joint
  - Contains: `joint_id`, `joint_name`, `position` (Vector3), `orientation` (Quaternion), `confidence_level`

- `get_joint_name(joint_id: int) -> String`
  - Returns the name of a joint by ID

- `get_joint_count() -> int`
  - Returns the total number of joints (32)

#### Joint IDs

The following joint IDs are available (0-31):

0. PELVIS
1. SPINE_NAVEL
2. SPINE_CHEST
3. NECK
4. CLAVICLE_LEFT
5. SHOULDER_LEFT
6. ELBOW_LEFT
7. WRIST_LEFT
8. HAND_LEFT
9. HANDTIP_LEFT
10. THUMB_LEFT
11. CLAVICLE_RIGHT
12. SHOULDER_RIGHT
13. ELBOW_RIGHT
14. WRIST_RIGHT
15. HAND_RIGHT
16. HANDTIP_RIGHT
17. THUMB_RIGHT
18. HIP_LEFT
19. KNEE_LEFT
20. ANKLE_LEFT
21. FOOT_LEFT
22. HIP_RIGHT
23. KNEE_RIGHT
24. ANKLE_RIGHT
25. FOOT_RIGHT
26. HEAD
27. NOSE
28. EYE_LEFT
29. EAR_LEFT
30. EYE_RIGHT
31. EAR_RIGHT

#### Confidence Levels

- 0: NONE (joint out of range)
- 1: LOW (occluded, predicted)
- 2: MEDIUM (good confidence)
- 3: HIGH (excellent confidence)

## Coordinate System

- Positions are returned in **meters** (converted from the SDK's native millimeters)
- The coordinate system follows the Kinect's coordinate system:
  - X: Right (from camera perspective)
  - Y: Up
  - Z: Forward (away from camera)
- You may need to apply transformations to match your Godot scene's coordinate system

## Troubleshooting

### Library Not Loading
- Ensure the compiled library is in the correct `bin/<platform>/` folder
- Check that all required SDK runtime libraries are accessible (in PATH on Windows, LD_LIBRARY_PATH on Linux)
- Verify the `.gdextension` file points to the correct library name

### No Bodies Detected
- Ensure good lighting conditions
- Make sure subjects are within the camera's field of view
- Check that subjects are not occluded
- Verify the camera is properly calibrated

### Performance Issues
- Try using CPU mode if GPU is unavailable or causing issues
- Reduce the depth camera resolution
- Ensure you're using CUDA/TensorRT if available for better performance

## License

This extension is provided as-is. The Azure Kinect Body Tracking SDK is subject to Microsoft's license terms.
