#pragma once

#include "godot_cpp/classes/ref.hpp"
#include "godot_cpp/variant/dictionary.hpp"
#include "godot_cpp/variant/array.hpp"
#include "godot_cpp/variant/vector3.hpp"
#include "godot_cpp/variant/quaternion.hpp"
#include "godot_cpp/variant/packed_byte_array.hpp"

#include <k4arecord/playback.h>
#include <k4a/k4a.h>
#include <k4abt.h>
#include <string>
#include <vector>

using namespace godot;

class KinectBodyTracker : public RefCounted {
    GDCLASS(KinectBodyTracker, RefCounted)

protected:
    static void _bind_methods();

public:
    KinectBodyTracker();
    ~KinectBodyTracker() override;

    // Initialization and cleanup
    bool initialize_device(int device_id = 0, int depth_mode = 1, int processing_mode = 2);
    bool initialize_offline(const String& file_path, int processing_mode = 2);
    void shutdown();

    // Update and get data
    bool update();
    int get_body_count() const;
    
    // Get skeleton data for a specific body
    Dictionary get_body_data(int body_index) const;
    Dictionary get_joint_data(int body_index, int joint_id) const;
    
    // Color video stream
    bool enable_color_stream(int color_resolution = 2);
    PackedByteArray get_color_image() const;
    int get_color_width() const;
    int get_color_height() const;
    
    // Joint helpers
    static String get_joint_name(int joint_id);
    static int get_joint_count();

private:
    k4a_device_t m_device = nullptr;
    k4a_playback_t m_playback = nullptr;
    k4abt_tracker_t m_tracker = nullptr;
    k4a_calibration_t m_sensor_calibration;
    
    bool m_is_device = false;
    bool m_initialized = false;
    bool m_color_enabled = false;
    k4a_color_resolution_t m_color_resolution = K4A_COLOR_RESOLUTION_OFF;
    
    // Current frame data
    mutable std::vector<k4abt_body_t> m_current_bodies;
    mutable bool m_has_new_frame = false;
    mutable k4a_capture_t m_last_capture = nullptr;
    
    bool _initialize_tracker(const k4a_calibration_t& calibration, int processing_mode, const char* model_path = nullptr);
    void _clear_current_frame();
    void _release_last_capture();
};

