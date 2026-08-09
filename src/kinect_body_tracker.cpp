#include "kinect_body_tracker.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/variant/quaternion.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>

#include <iostream>

using namespace godot;

// Joint name mapping based on k4abttypes.h
static const char* JOINT_NAMES[] = {
    "PELVIS",
    "SPINE_NAVEL",
    "SPINE_CHEST",
    "NECK",
    "CLAVICLE_LEFT",
    "SHOULDER_LEFT",
    "ELBOW_LEFT",
    "WRIST_LEFT",
    "HAND_LEFT",
    "HANDTIP_LEFT",
    "THUMB_LEFT",
    "CLAVICLE_RIGHT",
    "SHOULDER_RIGHT",
    "ELBOW_RIGHT",
    "WRIST_RIGHT",
    "HAND_RIGHT",
    "HANDTIP_RIGHT",
    "THUMB_RIGHT",
    "HIP_LEFT",
    "KNEE_LEFT",
    "ANKLE_LEFT",
    "FOOT_LEFT",
    "HIP_RIGHT",
    "KNEE_RIGHT",
    "ANKLE_RIGHT",
    "FOOT_RIGHT",
    "HEAD",
    "NOSE",
    "EYE_LEFT",
    "EAR_LEFT",
    "EYE_RIGHT",
    "EAR_RIGHT"
};

void KinectBodyTracker::_bind_methods() {
    ClassDB::bind_method(D_METHOD("initialize_device", "device_id", "depth_mode", "color_resolution", "processing_mode"), 
                         &KinectBodyTracker::initialize_device, DEFVAL(0), DEFVAL(1), DEFVAL(0), DEFVAL(2));
    ClassDB::bind_method(D_METHOD("initialize_offline", "file_path", "processing_mode"), 
                         &KinectBodyTracker::initialize_offline, DEFVAL(2));
    ClassDB::bind_method(D_METHOD("shutdown"), &KinectBodyTracker::shutdown);
    ClassDB::bind_method(D_METHOD("update"), &KinectBodyTracker::update);
    ClassDB::bind_method(D_METHOD("get_body_count"), &KinectBodyTracker::get_body_count);
    ClassDB::bind_method(D_METHOD("get_body_data", "body_index"), &KinectBodyTracker::get_body_data);
    ClassDB::bind_method(D_METHOD("get_joint_data", "body_index", "joint_id"), &KinectBodyTracker::get_joint_data);
    ClassDB::bind_static_method("KinectBodyTracker", D_METHOD("get_joint_name", "joint_id"), &KinectBodyTracker::get_joint_name);
    ClassDB::bind_static_method("KinectBodyTracker", D_METHOD("get_joint_count"), &KinectBodyTracker::get_joint_count);
    
    // Video feed methods
    ClassDB::bind_method(D_METHOD("get_color_image"), &KinectBodyTracker::get_color_image);
    ClassDB::bind_method(D_METHOD("get_depth_image"), &KinectBodyTracker::get_depth_image);
    ClassDB::bind_method(D_METHOD("get_ir_image"), &KinectBodyTracker::get_ir_image);
    ClassDB::bind_method(D_METHOD("get_color_image_info"), &KinectBodyTracker::get_color_image_info);
    ClassDB::bind_method(D_METHOD("get_depth_image_info"), &KinectBodyTracker::get_depth_image_info);
    ClassDB::bind_method(D_METHOD("get_ir_image_info"), &KinectBodyTracker::get_ir_image_info);
    ClassDB::bind_method(D_METHOD("has_color_image"), &KinectBodyTracker::has_color_image);
    ClassDB::bind_method(D_METHOD("has_depth_image"), &KinectBodyTracker::has_depth_image);
    ClassDB::bind_method(D_METHOD("has_ir_image"), &KinectBodyTracker::has_ir_image);
}

KinectBodyTracker::KinectBodyTracker() {
    m_device = nullptr;
    m_playback = nullptr;
    m_tracker = nullptr;
    m_is_device = false;
    m_initialized = false;
}

KinectBodyTracker::~KinectBodyTracker() {
    shutdown();
}

bool KinectBodyTracker::_initialize_tracker(const k4a_calibration_t& calibration, int processing_mode, const char* model_path) {
    if (m_tracker != nullptr) {
        k4abt_tracker_shutdown(m_tracker);
        k4abt_tracker_destroy(m_tracker);
        m_tracker = nullptr;
    }

    k4abt_tracker_configuration_t tracker_config = K4ABT_TRACKER_CONFIG_DEFAULT;
    
    // Map processing mode: 0=GPU, 1=CPU, 2=CUDA, 3=TENSORRT, 4=DIRECTML
    switch (processing_mode) {
        case 0:
            tracker_config.processing_mode = K4ABT_TRACKER_PROCESSING_MODE_GPU;
            break;
        case 1:
            tracker_config.processing_mode = K4ABT_TRACKER_PROCESSING_MODE_CPU;
            break;
        case 2:
            tracker_config.processing_mode = K4ABT_TRACKER_PROCESSING_MODE_GPU_CUDA;
            break;
        case 3:
            tracker_config.processing_mode = K4ABT_TRACKER_PROCESSING_MODE_GPU_TENSORRT;
            break;
        case 4:
#ifdef _WIN32
            tracker_config.processing_mode = K4ABT_TRACKER_PROCESSING_MODE_GPU_DIRECTML;
#else
            std::cerr << "DIRECTML not available on this platform, falling back to CUDA" << std::endl;
            tracker_config.processing_mode = K4ABT_TRACKER_PROCESSING_MODE_GPU_CUDA;
#endif
            break;
        default:
            tracker_config.processing_mode = K4ABT_TRACKER_PROCESSING_MODE_GPU_CUDA;
            break;
    }

    tracker_config.model_path = model_path;

    k4a_result_t result = k4abt_tracker_create(&calibration, tracker_config, &m_tracker);
    if (result != K4A_RESULT_SUCCEEDED) {
        std::cerr << "Body tracker initialization failed!" << std::endl;
        return false;
    }

    return true;
}

bool KinectBodyTracker::initialize_device(int device_id, int depth_mode, int color_resolution, int processing_mode) {
    if (m_initialized) {
        shutdown();
    }

    // Map depth mode: 0=OFF, 1=NFOV_UNBINNED, 2=NFOV_2X2BINNED, 3=WFOV_2X2BINNED, 4=WFOV_UNBINNED
    k4a_depth_mode_t k4a_depth_mode = K4A_DEPTH_MODE_NFOV_UNBINNED;
    switch (depth_mode) {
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
    
    // Map color resolution: 0=OFF, 1=720P, 2=1080P, 3=1440P, 4=1536P, 5=2160P, 6=3072P
    k4a_color_resolution_t k4a_color_resolution = K4A_COLOR_RESOLUTION_OFF;
    switch (color_resolution) {
        case 1:
            k4a_color_resolution = K4A_COLOR_RESOLUTION_720P;
            break;
        case 2:
            k4a_color_resolution = K4A_COLOR_RESOLUTION_1080P;
            break;
        case 3:
            k4a_color_resolution = K4A_COLOR_RESOLUTION_1440P;
            break;
        case 4:
            k4a_color_resolution = K4A_COLOR_RESOLUTION_1536P;
            break;
        case 5:
            k4a_color_resolution = K4A_COLOR_RESOLUTION_2160P;
            break;
        case 6:
            k4a_color_resolution = K4A_COLOR_RESOLUTION_3072P;
            break;
        default:
            k4a_color_resolution = K4A_COLOR_RESOLUTION_OFF;
            break;
    }

    k4a_result_t result = k4a_device_open(device_id, &m_device);
    if (result != K4A_RESULT_SUCCEEDED) {
        std::cerr << "Failed to open K4A Device!" << std::endl;
        return false;
    }

    // Start camera
    k4a_device_configuration_t device_config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
    device_config.depth_mode = k4a_depth_mode;
    device_config.color_resolution = k4a_color_resolution;
    device_config.color_format = K4A_IMAGE_FORMAT_COLOR_MJPG;
    device_config.camera_fps = K4A_FRAMES_PER_SECOND_30;

    result = k4a_device_start_cameras(m_device, &device_config);
    if (result != K4A_RESULT_SUCCEEDED) {
        std::cerr << "Failed to start K4A cameras!" << std::endl;
        k4a_device_close(m_device);
        m_device = nullptr;
        return false;
    }

    // Get calibration
    result = k4a_device_get_calibration(m_device, k4a_depth_mode, k4a_color_resolution, &m_sensor_calibration);
    if (result != K4A_RESULT_SUCCEEDED) {
        std::cerr << "Failed to get calibration!" << std::endl;
        k4a_device_stop_cameras(m_device);
        k4a_device_close(m_device);
        m_device = nullptr;
        return false;
    }

    // Initialize tracker
    if (!_initialize_tracker(m_sensor_calibration, processing_mode)) {
        k4a_device_stop_cameras(m_device);
        k4a_device_close(m_device);
        m_device = nullptr;
        return false;
    }

    m_is_device = true;
    m_initialized = true;

    std::cout << "Kinect Body Tracker initialized (Device mode)" << std::endl;
    return true;
}

bool KinectBodyTracker::initialize_offline(const String& file_path, int processing_mode) {
    if (m_initialized) {
        shutdown();
    }

    std::string file_path_std = file_path.utf8().get_data();
    
    k4a_result_t result = k4a_playback_open(file_path_std.c_str(), &m_playback);
    if (result != K4A_RESULT_SUCCEEDED) {
        std::cerr << "Failed to open recording: " << file_path_std << std::endl;
        return false;
    }

    result = k4a_playback_get_calibration(m_playback, &m_sensor_calibration);
    if (result != K4A_RESULT_SUCCEEDED) {
        std::cerr << "Failed to get calibration from file!" << std::endl;
        k4a_playback_close(m_playback);
        m_playback = nullptr;
        return false;
    }

    // Initialize tracker
    if (!_initialize_tracker(m_sensor_calibration, processing_mode)) {
        k4a_playback_close(m_playback);
        m_playback = nullptr;
        return false;
    }

    m_is_device = false;
    m_initialized = true;

    std::cout << "Kinect Body Tracker initialized (Offline mode: " << file_path_std << ")" << std::endl;
    return true;
}

void KinectBodyTracker::shutdown() {
    _clear_current_frame();

    if (m_tracker != nullptr) {
        k4abt_tracker_shutdown(m_tracker);
        k4abt_tracker_destroy(m_tracker);
        m_tracker = nullptr;
    }

    if (m_device != nullptr) {
        k4a_device_stop_cameras(m_device);
        k4a_device_close(m_device);
        m_device = nullptr;
    }

    if (m_playback != nullptr) {
        k4a_playback_close(m_playback);
        m_playback = nullptr;
    }

    m_is_device = false;
    m_initialized = false;

    std::cout << "Kinect Body Tracker shut down" << std::endl;
}

void KinectBodyTracker::_clear_current_frame() {
    m_current_bodies.clear();
    m_has_new_frame = false;
}

void KinectBodyTracker::_release_cached_images() {
    if (m_current_capture != nullptr) {
        k4a_capture_release(m_current_capture);
        m_current_capture = nullptr;
    }
    if (m_current_color_image != nullptr) {
        k4a_image_release(m_current_color_image);
        m_current_color_image = nullptr;
    }
    if (m_current_depth_image != nullptr) {
        k4a_image_release(m_current_depth_image);
        m_current_depth_image = nullptr;
    }
    if (m_current_ir_image != nullptr) {
        k4a_image_release(m_current_ir_image);
        m_current_ir_image = nullptr;
    }
}

void KinectBodyTracker::_cache_images_from_capture(k4a_capture_t capture) {
    _release_cached_images();
    
    if (capture == nullptr) {
        return;
    }
    
    // Keep a reference to the capture
    m_current_capture = capture;
    k4a_capture_reference(m_current_capture);
    
    // Cache individual images
    m_current_color_image = k4a_capture_get_color_image(capture);
    m_current_depth_image = k4a_capture_get_depth_image(capture);
    m_current_ir_image = k4a_capture_get_ir_image(capture);
}

bool KinectBodyTracker::update() {
    if (!m_initialized || m_tracker == nullptr) {
        return false;
    }

    _clear_current_frame();
    _release_cached_images();

    k4a_capture_t sensor_capture = nullptr;
    bool got_capture = false;

    if (m_is_device) {
        // Device mode - non-blocking capture
        k4a_wait_result_t get_capture_result = k4a_device_get_capture(m_device, &sensor_capture, 0);
        if (get_capture_result == K4A_WAIT_RESULT_SUCCEEDED) {
            got_capture = true;
        } else if (get_capture_result != K4A_WAIT_RESULT_TIMEOUT) {
            std::cerr << "Get depth capture returned error: " << get_capture_result << std::endl;
            return false;
        }
    } else {
        // Offline mode - blocking capture
        k4a_stream_result_t playback_result = k4a_playback_get_next_capture(m_playback, &sensor_capture);
        if (playback_result == K4A_STREAM_RESULT_SUCCEEDED) {
            got_capture = true;
        } else if (playback_result == K4A_STREAM_RESULT_EOF) {
            // End of file reached
            return false;
        }
    }

    if (got_capture && sensor_capture != nullptr) {
        // Cache images before enqueueing
        _cache_images_from_capture(sensor_capture);
        
        // Enqueue capture to tracker
        k4a_wait_result_t queue_result = k4abt_tracker_enqueue_capture(m_tracker, sensor_capture, K4A_WAIT_INFINITE);
        k4a_capture_release(sensor_capture);

        if (queue_result == K4A_WAIT_RESULT_FAILED) {
            std::cerr << "Error! Add capture to tracker process queue failed!" << std::endl;
            return false;
        }
    }

    // Pop result from tracker
    k4abt_frame_t body_frame = nullptr;
    k4a_wait_result_t pop_result = k4abt_tracker_pop_result(m_tracker, &body_frame, 0);
    
    if (pop_result == K4A_WAIT_RESULT_SUCCEEDED) {
        uint32_t num_bodies = k4abt_frame_get_num_bodies(body_frame);
        
        for (uint32_t i = 0; i < num_bodies; i++) {
            k4abt_body_t body;
            body.id = k4abt_frame_get_body_id(body_frame, i);
            
            k4a_result_t skeleton_result = k4abt_frame_get_body_skeleton(body_frame, i, &body.skeleton);
            if (skeleton_result == K4A_RESULT_SUCCEEDED) {
                m_current_bodies.push_back(body);
            }
        }

        k4abt_frame_release(body_frame);
        m_has_new_frame = !m_current_bodies.empty();
        return m_has_new_frame;
    }

    return false;
}

int KinectBodyTracker::get_body_count() const {
    return static_cast<int>(m_current_bodies.size());
}

Dictionary KinectBodyTracker::get_body_data(int body_index) const {
    Dictionary body_dict;
    
    if (body_index < 0 || body_index >= static_cast<int>(m_current_bodies.size())) {
        return body_dict;
    }

    const k4abt_body_t& body = m_current_bodies[body_index];
    
    body_dict["id"] = static_cast<int64_t>(body.id);
    
    Array joints_array;
    for (int joint_idx = 0; joint_idx < K4ABT_JOINT_COUNT; joint_idx++) {
        Dictionary joint_dict = get_joint_data(body_index, joint_idx);
        if (!joint_dict.is_empty()) {
            joints_array.push_back(joint_dict);
        }
    }
    
    body_dict["joints"] = joints_array;
    
    return body_dict;
}

Dictionary KinectBodyTracker::get_joint_data(int body_index, int joint_id) const {
    Dictionary joint_dict;
    
    if (body_index < 0 || body_index >= static_cast<int>(m_current_bodies.size())) {
        return joint_dict;
    }
    
    if (joint_id < 0 || joint_id >= K4ABT_JOINT_COUNT) {
        return joint_dict;
    }

    const k4abt_body_t& body = m_current_bodies[body_index];
    const k4abt_joint_t& joint = body.skeleton.joints[joint_id];
    
    joint_dict["joint_id"] = joint_id;
    joint_dict["joint_name"] = String(JOINT_NAMES[joint_id]);
    joint_dict["confidence_level"] = static_cast<int64_t>(joint.confidence_level);
    
    // Position (in millimeters, convert to meters for Godot)
    Vector3 position(
        joint.position.xyz.x / 1000.0f,
        joint.position.xyz.y / 1000.0f,
        joint.position.xyz.z / 1000.0f
    );
    joint_dict["position"] = position;
    
    // Orientation (quaternion)
    Quaternion orientation(
        joint.orientation.v[0],  // w
        joint.orientation.v[1],  // x
        joint.orientation.v[2],  // y
        joint.orientation.v[3]   // z
    );
    joint_dict["orientation"] = orientation;
    
    return joint_dict;
}

String KinectBodyTracker::get_joint_name(int joint_id) {
    if (joint_id < 0 || joint_id >= K4ABT_JOINT_COUNT) {
        return "UNKNOWN";
    }
    return String(JOINT_NAMES[joint_id]);
}

int KinectBodyTracker::get_joint_count() {
    return K4ABT_JOINT_COUNT;
}

// Video feed methods implementation

bool KinectBodyTracker::has_color_image() const {
    return m_current_color_image != nullptr;
}

bool KinectBodyTracker::has_depth_image() const {
    return m_current_depth_image != nullptr;
}

bool KinectBodyTracker::has_ir_image() const {
    return m_current_ir_image != nullptr;
}

Dictionary KinectBodyTracker::get_color_image_info() const {
    Dictionary info;
    if (m_current_color_image == nullptr) {
        return info;
    }
    
    info["width"] = k4a_image_get_width_pixels(m_current_color_image);
    info["height"] = k4a_image_get_height_pixels(m_current_color_image);
    info["stride"] = k4a_image_get_stride_bytes(m_current_color_image);
    info["format"] = static_cast<int64_t>(k4a_image_get_format(m_current_color_image));
    info["timestamp_usec"] = static_cast<int64_t>(k4a_image_get_timestamp_usec(m_current_color_image));
    
    return info;
}

Dictionary KinectBodyTracker::get_depth_image_info() const {
    Dictionary info;
    if (m_current_depth_image == nullptr) {
        return info;
    }
    
    info["width"] = k4a_image_get_width_pixels(m_current_depth_image);
    info["height"] = k4a_image_get_height_pixels(m_current_depth_image);
    info["stride"] = k4a_image_get_stride_bytes(m_current_depth_image);
    info["format"] = static_cast<int64_t>(k4a_image_get_format(m_current_depth_image));
    info["timestamp_usec"] = static_cast<int64_t>(k4a_image_get_timestamp_usec(m_current_depth_image));
    
    return info;
}

Dictionary KinectBodyTracker::get_ir_image_info() const {
    Dictionary info;
    if (m_current_ir_image == nullptr) {
        return info;
    }
    
    info["width"] = k4a_image_get_width_pixels(m_current_ir_image);
    info["height"] = k4a_image_get_height_pixels(m_current_ir_image);
    info["stride"] = k4a_image_get_stride_bytes(m_current_ir_image);
    info["format"] = static_cast<int64_t>(k4a_image_get_format(m_current_ir_image));
    info["timestamp_usec"] = static_cast<int64_t>(k4a_image_get_timestamp_usec(m_current_ir_image));
    
    return info;
}

PackedByteArray KinectBodyTracker::get_color_image() const {
    PackedByteArray result;
    
    if (m_current_color_image == nullptr) {
        return result;
    }
    
    uint8_t* buffer = k4a_image_get_buffer(m_current_color_image);
    size_t buffer_size = k4a_image_get_size(m_current_color_image);
    
    result.resize(buffer_size);
    for (size_t i = 0; i < buffer_size; i++) {
        result.set(i, buffer[i]);
    }
    
    return result;
}

PackedByteArray KinectBodyTracker::get_depth_image() const {
    PackedByteArray result;
    
    if (m_current_depth_image == nullptr) {
        return result;
    }
    
    uint8_t* buffer = k4a_image_get_buffer(m_current_depth_image);
    size_t buffer_size = k4a_image_get_size(m_current_depth_image);
    
    result.resize(buffer_size);
    for (size_t i = 0; i < buffer_size; i++) {
        result.set(i, buffer[i]);
    }
    
    return result;
}

PackedByteArray KinectBodyTracker::get_ir_image() const {
    PackedByteArray result;
    
    if (m_current_ir_image == nullptr) {
        return result;
    }
    
    uint8_t* buffer = k4a_image_get_buffer(m_current_ir_image);
    size_t buffer_size = k4a_image_get_size(m_current_ir_image);
    
    result.resize(buffer_size);
    for (size_t i = 0; i < buffer_size; i++) {
        result.set(i, buffer[i]);
    }
    
    return result;
}
