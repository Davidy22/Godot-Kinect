# Kinect Video Feed Access in Godot

This document explains how to access the raw video feeds (color, depth, and IR) from the Azure Kinect sensor using the extended `KinectBodyTracker` class.

## Overview

The `KinectBodyTracker` class has been extended to provide access to the plain video feed from the camera, similar to the example from the [Azure Kinect Sensor SDK streaming example](https://raw.githubusercontent.com/microsoft/Azure-Kinect-Sensor-SDK/refs/heads/develop/examples/streaming/main.c).

You can now access three types of images:
- **Color Image**: RGB/MJPEG color camera feed
- **Depth Image**: 16-bit depth data (distance in millimeters)
- **IR Image**: 16-bit infrared camera feed

## Setup

### 1. Initialize the Device with Color Camera Enabled

When initializing the device, you must specify a color resolution to enable the color camera. The default is OFF (0), which only enables the depth camera.

```gdscript
var kinect = KinectBodyTracker.new()

# Parameters: device_id, depth_mode, color_resolution, processing_mode
# depth_mode: 0=OFF, 1=NFOV_UNBINNED, 2=NFOV_2X2BINNED, 3=WFOV_2X2BINNED, 4=WFOV_UNBINNED
# color_resolution: 0=OFF, 1=720P, 2=1080P, 3=1440P, 4=1536P, 5=2160P, 6=3072P
# processing_mode: 0=GPU, 1=CPU, 2=CUDA, 3=TENSORRT, 4=DIRECTML

var success = kinect.initialize_device(0, 1, 5, 2)  # Device 0, NFOV_UNBINNED, 2160P color, CUDA
if not success:
    print("Failed to initialize Kinect")
    return
```

### 2. Update Loop

Call `update()` every frame to capture new frames. This will cache the latest images internally.

```gdscript
func _process(delta):
    if kinect.update():
        # New body tracking data available
        var body_count = kinect.get_body_count()
        print("Bodies detected: ", body_count)
    
    # Video feeds are always available after update() if cameras are enabled
    if kinect.has_color_image():
        var color_data = kinect.get_color_image()
        # Process color data...
```

## API Reference

### Check Image Availability

```gdscript
# Check if images are available from the last update
var has_color = kinect.has_color_image()
var has_depth = kinect.has_depth_image()
var has_ir = kinect.has_ir_image()
```

### Get Image Metadata

Get information about each image type:

```gdscript
var color_info = kinect.get_color_image_info()
if not color_info.is_empty():
    print("Color width: ", color_info["width"])
    print("Color height: ", color_info["height"])
    print("Color stride: ", color_info["stride"])
    print("Color format: ", color_info["format"])
    print("Timestamp (μs): ", color_info["timestamp_usec"])

var depth_info = kinect.get_depth_image_info()
var ir_info = kinect.get_ir_image_info()
```

**Info Dictionary Keys:**
- `width` (int): Width in pixels
- `height` (int): Height in pixels
- `stride` (int): Bytes per row
- `format` (int): K4A image format enum value
- `timestamp_usec` (int): Timestamp in microseconds

### Get Raw Image Data

Get the raw byte data for each image type:

```gdscript
# Get color image as PackedByteArray (MJPEG encoded by default)
var color_bytes = kinect.get_color_image()
if not color_bytes.is_empty():
    # Save to file or process
    var file = FileAccess.open("user://color_frame.jpg", FileAccess.WRITE)
    file.store_buffer(color_bytes)
    file.close()

# Get depth image as PackedByteArray (16-bit uint, little-endian)
var depth_bytes = kinect.get_depth_image()
if not depth_bytes.is_empty():
    # Each pixel is 2 bytes (uint16_t), representing distance in millimeters
    pass

# Get IR image as PackedByteArray (16-bit uint, little-endian)
var ir_bytes = kinect.get_ir_image()
if not ir_bytes.is_empty():
    # Each pixel is 2 bytes (uint16_t), representing IR intensity
    pass
```

## Processing Examples

### Converting Depth Data to Usable Values

Depth data comes as 16-bit unsigned integers representing distance in millimeters:

```gdscript
func process_depth_image(depth_bytes: PackedByteArray, width: int, height: int) -> Array:
    var depth_values = []
    
    # Each pixel is 2 bytes (uint16)
    for y in range(height):
        var row = []
        for x in range(width):
            var idx = (y * width + x) * 2
            if idx + 1 < depth_bytes.size():
                # Little-endian uint16
                var distance_mm = depth_bytes[idx] | (depth_bytes[idx + 1] << 8)
                row.append(distance_mm)
        depth_values.append(row)
    
    return depth_values
```

### Creating a Texture from Color Data

Since color images are MJPG-encoded by default, you need to decode them:

```gdscript
func load_color_texture(color_bytes: PackedByteArray) -> Texture2D:
    if color_bytes.is_empty():
        return null
    
    # Save to temporary file
    var temp_path = "user://temp_color.jpg"
    var file = FileAccess.open(temp_path, FileAccess.WRITE)
    file.store_buffer(color_bytes)
    file.close()
    
    # Load as texture
    var image = Image.new()
    var error = image.load_jpg_from_file(temp_path)
    if error != OK:
        return null
    
    var texture = ImageTexture.create_from_image(image)
    return texture
```

### Visualizing Depth as Grayscale

```gdscript
func create_depth_visualization(depth_bytes: PackedByteArray, width: int, height: int, max_distance_mm: int = 8000) -> Image:
    var image = Image.create(width, height, false, Image.FORMAT_L8)
    
    for y in range(height):
        for x in range(width):
            var idx = (y * width + x) * 2
            if idx + 1 < depth_bytes.size():
                var distance_mm = depth_bytes[idx] | (depth_bytes[idx + 1] << 8)
                
                # Map distance to 0-255 grayscale
                var grayscale = clamp(int((distance_mm / float(max_distance_mm)) * 255), 0, 255)
                image.set_pixel(x, y, Color(grayscale / 255.0, grayscale / 255.0, grayscale / 255.0))
    
    return image
```

## Complete Example

```gdscript
extends Node3D

var kinect: KinectBodyTracker
var color_texture: Texture2D
var depth_texture: Texture2D

func _ready():
    kinect = KinectBodyTracker.new()
    
    # Initialize with both depth and color cameras
    if not kinect.initialize_device(0, 1, 2, 2):  # 720p color for faster processing
        print("Failed to initialize Kinect")
        return
    
    print("Kinect initialized successfully")
    print("Color info: ", kinect.get_color_image_info())
    print("Depth info: ", kinect.get_depth_image_info())

func _process(delta):
    if not kinect:
        return
    
    # Update to get latest frame
    kinect.update()
    
    # Get body tracking data
    var body_count = kinect.get_body_count()
    if body_count > 0:
        var body = kinect.get_body_data(0)
        print("Body ID: ", body.get("id"))
    
    # Get color image
    if kinect.has_color_image():
        var color_bytes = kinect.get_color_image()
        var color_info = kinect.get_color_image_info()
        
        # You can save or process the color data here
        # For example, save every 30th frame:
        # if Engine.get_frames_drawn() % 30 == 0:
        #     var file = FileAccess.open("user://frame_%d.jpg" % Engine.get_frames_drawn(), FileAccess.WRITE)
        #     file.store_buffer(color_bytes)
        #     file.close()
    
    # Get depth image
    if kinect.has_depth_image():
        var depth_bytes = kinect.get_depth_image()
        var depth_info = kinect.get_depth_image_info()
        
        # Process depth data
        var width = depth_info["width"]
        var height = depth_info["height"]
        # Create visualization or analyze depth values...

func _exit_tree():
    if kinect:
        kinect.shutdown()
```

## Important Notes

1. **Memory Management**: Images are cached internally and released automatically on the next `update()` call or when `shutdown()` is called. Always call `shutdown()` when done.

2. **Performance**: Getting image data copies the buffer to a `PackedByteArray`. For high-frequency access, consider caching the result within a frame.

3. **Color Format**: By default, color images are MJPG-encoded to reduce bandwidth. If you need uncompressed RGB, you'll need to modify the source code to use `K4A_IMAGE_FORMAT_COLOR_BGRA32`.

4. **Depth Units**: Depth values are in millimeters. A value of 0 typically means invalid/no data.

5. **Synchronization**: Color, depth, and IR images from the same capture are hardware-synchronized.

## Troubleshooting

**No color image available:**
- Ensure `color_resolution` parameter is not 0 (OFF) when calling `initialize_device()`
- Check that your device supports the requested resolution

**Empty byte arrays:**
- Make sure you're calling `update()` before accessing images
- Verify the camera is properly connected and has permissions

**Poor performance:**
- Lower the color resolution (e.g., use 720P instead of 2160P)
- Consider processing images less frequently than every frame
