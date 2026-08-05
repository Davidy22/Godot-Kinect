#include "kinect_color_camera.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/classes/image.hpp>

#include <iostream>

using namespace godot;

void KinectColorCamera::_bind_methods() {
    ClassDB::bind_method(D_METHOD("initialize_device", "device_id", "color_resolution", "depth_mode"), 
                         &KinectColorCamera::initialize_device, DEFVAL(0), DEFVAL(2), DEFVAL(1));
    ClassDB::bind_method(D_METHOD("shutdown"), &KinectColorCamera::shutdown);
    ClassDB::bind_method(D_METHOD("capture_color_frame"), &KinectColorCamera::capture_color_frame);
    ClassDB::bind_method(D_METHOD("has_new_frame"), &KinectColorCamera::has_new_frame);
    ClassDB::bind_method(D_METHOD("get_color_data"), &KinectColorCamera::get_color_data);
    ClassDB::bind_method(D_METHOD("get_color_image"), &KinectColorCamera::get_color_image);
    ClassDB::bind_method(D_METHOD("get_width"), &KinectColorCamera::get_width);
    ClassDB::bind_method(D_METHOD("get_height"), &KinectColorCamera::get_height);
    ClassDB::bind_method(D_METHOD("get_stride"), &KinectColorCamera::get_stride);
    ClassDB::bind_method(D_METHOD("get_format"), &KinectColorCamera::get_format);
}

KinectColorCamera::KinectColorCamera() {
    m_device = nullptr;
    m_current_capture = nullptr;
    m_initialized = false;
    m_has_new_frame = false;
}

KinectColorCamera::~KinectColorCamera() {
    shutdown();
}

bool KinectColorCamera::initialize_device(int device_id, int color_resolution, int depth_mode) {
    if (m_initialized) {
        shutdown();
    }

    // Map color resolution: 0=720p, 1=1080p, 2=1440p, 3=1536p, 4=2160p, 5=3072p
    k4a_color_resolution_t k4a_color_res = K4A_COLOR_RESOLUTION_1080P;
    switch (color_resolution) {
        case 0:
            k4a_color_res = K4A_COLOR_RESOLUTION_720P;
            break;
        case 1:
            k4a_color_res = K4A_COLOR_RESOLUTION_1080P;
            break;
        case 2:
            k4a_color_res = K4A_COLOR_RESOLUTION_1440P;
            break;
        case 3:
            k4a_color_res = K4A_COLOR_RESOLUTION_1536P;
            break;
        case 4:
            k4a_color_res = K4A_COLOR_RESOLUTION_2160P;
            break;
        case 5:
            k4a_color_res = K4A_COLOR_RESOLUTION_3072P;
            break;
        default:
            k4a_color_res = K4A_COLOR_RESOLUTION_1080P;
            break;
    }

    // Map depth mode: 0=OFF, 1=NFOV_UNBINNED, 2=NFOV_2X2BINNED, 3=WFOV_2X2BINNED, 4=WFOV_UNBINNED
    k4a_depth_mode_t k4a_depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;
    switch (depth_mode) {
        case 0:
            k4a_depth_mode = K4A_DEPTH_MODE_OFF;
            break;
        case 1:
            k4a_depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;
            break;
        case 2:
            k4a_depth_mode = K4A_DEPTH_MODE_NFOV_2X2BINNED;
            break;
        case 3:
            k4a_depth_mode = K4A_DEPTH_MODE_WFOV_2X2BINNED;
            break;
        case 4:
            k4a_depth_mode = K4A_DEPTH_MODE_WFOV_UNBINNED;
            break;
        default:
            k4a_depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;
            break;
    }

    k4a_result_t result = k4a_device_open(device_id, &m_device);
    if (result != K4A_RESULT_SUCCEEDED) {
        std::cerr << "Failed to open K4A Device!" << std::endl;
        return false;
    }

    // Start camera with color stream enabled
    k4a_device_configuration_t device_config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
    device_config.color_resolution = k4a_color_res;
    device_config.depth_mode = k4a_depth_mode;
    device_config.camera_fps = K4A_FRAMES_PER_SECOND_30;
    device_config.color_format = K4A_IMAGE_FORMAT_COLOR_MJPG;  // MJPEG for better performance
    device_config.synchronized_images_only = true;

    result = k4a_device_start_cameras(m_device, &device_config);
    if (result != K4A_RESULT_SUCCEEDED) {
        std::cerr << "Failed to start K4A cameras!" << std::endl;
        k4a_device_close(m_device);
        m_device = nullptr;
        return false;
    }

    // Get calibration to determine image dimensions
    k4a_calibration_t calibration;
    result = k4a_device_get_calibration(m_device, k4a_depth_mode, k4a_color_res, &calibration);
    if (result == K4A_RESULT_SUCCEEDED) {
        m_width = calibration.color_camera_calibration.resolution_width;
        m_height = calibration.color_camera_calibration.resolution_height;
        m_format = K4A_IMAGE_FORMAT_COLOR_MJPG;
        
        // Calculate stride based on format
        // For MJPG we'll decode to BGRA32
        m_stride = m_width * 4;  // BGRA32
        
        std::cout << "Kinect Color Camera initialized: " << m_width << "x" << m_height << std::endl;
    } else {
        std::cerr << "Failed to get calibration!" << std::endl;
        // Use default values
        m_width = 1920;
        m_height = 1080;
        m_stride = m_width * 4;
    }

    m_initialized = true;
    return true;
}

void KinectColorCamera::shutdown() {
    _clear_current_frame();

    if (m_device != nullptr) {
        k4a_device_stop_cameras(m_device);
        k4a_device_close(m_device);
        m_device = nullptr;
    }

    m_initialized = false;
    m_has_new_frame = false;

    std::cout << "Kinect Color Camera shut down" << std::endl;
}

void KinectColorCamera::_clear_current_frame() {
    if (m_current_capture != nullptr) {
        k4a_capture_release(m_current_capture);
        m_current_capture = nullptr;
    }
    m_has_new_frame = false;
}

bool KinectColorCamera::capture_color_frame() {
    if (!m_initialized || m_device == nullptr) {
        return false;
    }

    _clear_current_frame();

    // Wait for a capture (100ms timeout)
    k4a_wait_result_t result = k4a_device_get_capture(m_device, &m_current_capture, 100);
    
    if (result == K4A_WAIT_RESULT_SUCCEEDED) {
        m_has_new_frame = true;
        return true;
    } else if (result == K4A_WAIT_RESULT_TIMEOUT) {
        // No frame available within timeout
        return false;
    } else {
        std::cerr << "Error getting capture: " << result << std::endl;
        return false;
    }
}

PackedByteArray KinectColorCamera::get_color_data() const {
    PackedByteArray data;
    
    if (!m_has_new_frame || m_current_capture == nullptr) {
        return data;
    }

    k4a_image_t color_image = k4a_capture_get_color_image(m_current_capture);
    if (color_image == nullptr) {
        return data;
    }

    // Get image properties
    uint8_t* buffer = k4a_image_get_buffer(color_image);
    size_t buffer_size = k4a_image_get_size(color_image);
    k4a_image_format_t format = k4a_image_get_format(color_image);

    if (format == K4A_IMAGE_FORMAT_COLOR_MJPG) {
        // Return raw MJPEG data
        data.resize(buffer_size);
        memcpy(data.ptrw(), buffer, buffer_size);
    } else if (format == K4A_IMAGE_FORMAT_COLOR_BGRA32) {
        // Return raw BGRA32 data
        data.resize(buffer_size);
        memcpy(data.ptrw(), buffer, buffer_size);
    }

    k4a_image_release(color_image);
    return data;
}

Ref<Image> KinectColorCamera::get_color_image() const {
    Ref<Image> image;
    
    if (!m_has_new_frame || m_current_capture == nullptr) {
        return image;
    }

    k4a_image_t color_image = k4a_capture_get_color_image(m_current_capture);
    if (color_image == nullptr) {
        return image;
    }

    // Get image properties
    uint8_t* buffer = k4a_image_get_buffer(color_image);
    int width = k4a_image_get_width_pixels(color_image);
    int height = k4a_image_get_height_pixels(color_image);
    k4a_image_format_t format = k4a_image_get_format(color_image);

    if (format == K4A_IMAGE_FORMAT_COLOR_MJPG) {
        // Decompress MJPEG to BGRA32
        // Note: In production, you'd want to use a proper JPEG decoder
        // For now, we'll return nullptr for MJPEG frames
        std::cerr << "MJPEG decoding not implemented in this example" << std::endl;
    } else if (format == K4A_IMAGE_FORMAT_COLOR_BGRA32) {
        // Create Godot Image from BGRA32 data
        image.instantiate();
        size_t buffer_size = width * height * 4;  // BGRA32 = 4 bytes per pixel
        image->set_data(width, height, false, Image::FORMAT_RGBA8, 
                       PackedByteArray((const uint8_t*)buffer, buffer_size));
        
        // Flip vertically if needed (Azure Kinect images may be upside down)
        // image->flip_y();
    }

    k4a_image_release(color_image);
    return image;
}

String KinectColorCamera::get_format() const {
    switch (m_format) {
        case K4A_IMAGE_FORMAT_COLOR_MJPG:
            return "MJPG";
        case K4A_IMAGE_FORMAT_COLOR_BGRA32:
            return "BGRA32";
        case K4A_IMAGE_FORMAT_COLOR_YUY2:
            return "YUY2";
        default:
            return "UNKNOWN";
    }
}
