#pragma once

#include "godot_cpp/classes/ref_counted.hpp"
#include "godot_cpp/variant/dictionary.hpp"
#include "godot_cpp/variant/packed_byte_array.hpp"
#include "godot_cpp/classes/image.hpp"

#include <k4a/k4a.h>
#include <string>

using namespace godot;

class KinectColorCamera : public RefCounted {
    GDCLASS(KinectColorCamera, RefCounted)

protected:
    static void _bind_methods();

public:
    KinectColorCamera();
    ~KinectColorCamera() override;

    // Initialization and cleanup
    bool initialize_device(int device_id = 0, int color_resolution = 2, int depth_mode = 1);
    void shutdown();

    // Capture methods
    bool capture_color_frame();
    bool has_new_frame() const { return m_has_new_frame; }
    
    // Get raw color data
    PackedByteArray get_color_data() const;
    Ref<Image> get_color_image() const;
    
    // Frame info
    int get_width() const { return m_width; }
    int get_height() const { return m_height; }
    int get_stride() const { return m_stride; }
    String get_format() const;

private:
    k4a_device_t m_device = nullptr;
    k4a_capture_t m_current_capture = nullptr;
    
    bool m_initialized = false;
    bool m_has_new_frame = false;
    
    int m_width = 0;
    int m_height = 0;
    int m_stride = 0;
    k4a_image_format_t m_format = K4A_IMAGE_FORMAT_COLOR_MJPG;

    void _clear_current_frame();
};
