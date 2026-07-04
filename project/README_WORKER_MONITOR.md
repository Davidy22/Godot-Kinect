# Factory Worker Monitoring System

A Godot 4.x project for monitoring factory workers using an Orbbec/Kinect camera system. The system ensures workers follow a defined process and don't skip steps.

## Project Structure

```
project/
├── scenes/
│   └── main.tscn              # Main scene with UI and 3D workspace
├── scripts/
│   ├── main.gd                # Main scene controller
│   ├── process_manager.gd     # Process/stage/step management
│   ├── stage.gd               # Stage data model
│   ├── hand_collision_tracker.gd  # Hand collision detection
│   └── steps/
│       ├── step.gd            # Base step class
│       ├── enter_step.gd      # Step completed by entering area
│       └── sweep_step.gd      # Step completed by sweeping through area
├── ui/
│   ├── step_ui.gd             # UI component for displaying steps
│   ├── add_step_dialog.gd     # Dialog for adding new steps
│   └── edit_process_dialog.gd # Dialog for editing process structure
└── logs/
    └── sample_process.json    # Sample process file
```

## Core Features

### Process and Steps Model
- A **process** is an ordered list of **stages**
- Each **stage** contains one or more **steps**
- Within a stage, steps can be completed in any order
- A **step** is a collision volume (box/area) placed in the workspace

### Step Types
The system supports different step types through inheritance:
- **EnterStep**: Completed when a hand enters the collision area
- **SweepStep**: Completed when a hand sweeps through the area (enters then exits)

### Collision-Based Completion
- Collision objects are attached to left/right HANDTIP and THUMB joints
- Steps are completed when hand collision objects overlap step areas
- Collision detection runs continuously

### Stage Progression
- Steps within current stage can be completed in any order
- If a future stage step is triggered, an error notice is shown
- When all steps in a stage are complete, auto-advance to next stage
- When all stages complete, loop back to beginning

### Logging
- Timestamps recorded for step completions and errors
- Log viewable via "View Log" button

## UI Layout

### Left Side - Steps Display
- Shows steps of currently loaded process
- Multiple steps in same stage displayed horizontally
- Completed steps turn green

### Right Side - Controls
- **Load Process**: Load a saved process file
- **Save Process**: Save current process to file
- **Edit Process**: Open editor for rearranging/modifying steps
- **Add Step**: Add a new step with custom parameters
- **View Log**: Display event log
- **Toggle View**: Cycle through view modes (Skeleton Only, Camera Only, Camera+Skeleton)

## Usage

### Running the Application
1. Open the project in Godot 4.x
2. Set `res://scenes/main.tscn` as the main scene
3. Run the project

### Adding Steps
1. Click "Add Step" button
2. Enter step name
3. Select step type (enter/sweep)
4. Choose existing stage or create new stage
5. Set collision volume parameters:
   - Manual input (X, Y, Z position and box size)
   - Or use body tracking to record position from skeleton
6. Click OK

### Editing Process
1. Click "Edit Process" button
2. Select items in tree view (stages or steps)
3. Rename, reorder, or delete items
4. Changes are applied immediately

### Save/Load Process
Process files are saved as JSON with the following structure:
```json
{
  "stages": { "0": {...}, "1": {...} },
  "steps": { "0": {...}, "1": {...} },
  "stage_order": [0, 1],
  "current_stage_index": 0
}
```

## Integration with Orbbec/Kinect

The system uses the `KinectBodyTracker` GDExtension class (already implemented in `src/kinect_body_tracker.cpp`) to:
- Fetch skeleton data from the camera
- Track joint positions in real-time
- Update hand collision object positions

## Extending Step Types

To add a new step type:
1. Create a new script extending `Step.gd`
2. Override `is_step_completed(collision_events)` method
3. Register the type in `ProcessManager.load_process()` and `AddStepDialog`

Example:
```gdscript
class_name CustomStep
extends Step

func _init():
    step_type = "custom"

func is_step_completed(collision_events: Array) -> bool:
    # Custom completion logic here
    return false
```

## Error Handling

- Out-of-order step triggers show a red warning at top of screen
- Warnings automatically dismiss after 3 seconds
- All errors are logged with timestamps

## Coordinate System

All positions are in meters, matching the Kinect/Orbbec skeleton data output:
- X: Left/Right (positive = right)
- Y: Up/Down (positive = up)
- Z: Forward/Back (positive = forward from camera)
