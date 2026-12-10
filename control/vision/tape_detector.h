#pragma once
// Finds maze markers in a camera frame:
//   * BRIGHT YELLOW objects lying ON A WHITE background -> outlined in magenta
//     (a yellow frame around a yellow object would be invisible). Yellow on the
//     black maze walls, dull/ochre yellow and other colours are ignored.
//   * strips of WHITE tape (with black marker text) -> outlined in yellow;
//     OFF by default (detect_tape), kept for when it is wanted again.
//
// Runs on the operator laptop only (control), inside the video pipeline, so the
// robot does not spend a single CPU cycle on it. The maze is black with a black
// frame, so plain thresholds are enough: no OpenCV, no neural network, no extra
// DLLs for the MSYS2 build.
//
// Steps, all on a small copy of the frame (work_width pixels wide):
//   1. box-average B, G, R while downscaling; luma, chroma and hue per pixel;
//   2. yellow = hue in [yellow_hue_min, yellow_hue_max], strongly saturated
//      and bright; white = bright AND low chroma (not coloured);
//   3. 3x3 closing, so thin gaps do not cut an object in two;
//   4. 8-connected components, filtered by area, size, fill ratio and aspect;
//   5. yellow: a ring around the object must be mostly white (the background);
//      tape: boxes that touch or nearly touch are merged (text across a strip).
//
// Pure C++, no Qt and no GStreamer: tested in tests/test_tape_detector.cpp.

#include <cstdint>
#include <vector>

namespace vision {

// Axis-aligned rectangle in full-frame pixels.
struct Box {
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
};

struct TapeDetectorOptions {
    int work_width = 320;           // analysis resolution; lower = faster
    // Of the work image. 0.0008 keeps a ~40 px blob at 1280x720 (distant tape,
    // the videotestsrc ball) and still drops pinpoint glare.
    float min_area_fraction = 0.0008f;
    float max_area_fraction = 0.50f;    // larger = overexposed frame, not a marker
    int min_side = 3;               // work pixels

    // --- white tape (off by default) ---
    bool detect_tape = false;
    int min_threshold = 140;        // tape must be at least this bright (0..255)
    int white_max_chroma = 60;      // max(R,G,B) - min(R,G,B); above = coloured
    // Blob area / its box area. Low on purpose: a strip seen at an angle fills
    // only a quarter of its box. Still rejects thin lines and scattered noise.
    float min_fill = 0.20f;
    float merge_gap_fraction = 0.02f;   // of work width

    // --- bright yellow objects on white ---
    bool detect_yellow = true;
    int yellow_hue_min = 35;        // degrees; pure yellow is 60, orange ~30
    int yellow_hue_max = 75;        // greenish yellow ends here
    int yellow_min_saturation = 110;  // (max-min)*255/max, 0..255; "bright", not pale
    int yellow_min_value = 150;       // max(R,G,B), 0..255; drops dull/ochre yellow
    float square_min_fill = 0.50f;  // an object seen at an angle still fills half
    float square_max_aspect = 2.5f; // long side / short side, perspective allowed
    // Background check: a ring around the object, a quarter of its short side
    // wide (at least 2 work pixels), must be at least this share white.
    bool require_white_background = true;
    int white_bg_min_luma = 150;        // what counts as white paper/tape
    float white_bg_min_fraction = 0.55f;
};

class TapeDetector {
public:
    explicit TapeDetector(TapeDetectorOptions options = {}) : options_(options) {}

    // 4 bytes per pixel, B G R x order (GStreamer BGRx / BGRA). `stride` in bytes.
    // Returns the white-tape boxes; yellow squares are in yellowBoxes().
    const std::vector<Box>& detectBgrx(const uint8_t* data, int width, int height, int stride);
    // 1 byte per pixel. No colour, so only white tape is found.
    const std::vector<Box>& detectGray(const uint8_t* data, int width, int height, int stride);

    const std::vector<Box>& boxes() const noexcept { return boxes_; }
    // Bright yellow objects on white.
    const std::vector<Box>& yellowBoxes() const noexcept { return yellow_boxes_; }
    int lastThreshold() const noexcept { return threshold_; }

private:
    struct Shape {
        float min_fill;
        float max_aspect;  // <= 0: any aspect
    };

    template <typename Pixel>
    void downscale(int width, int height, Pixel pixel);
    void analyse(int width, int height);
    void close3x3();
    void components(const Shape& shape, std::vector<Box>& found);
    bool onWhite(const Box& work_box) const;
    void toFrame(const std::vector<Box>& work, int width, int height, std::vector<Box>& out) const;

    TapeDetectorOptions options_;
    int work_w_ = 0;
    int work_h_ = 0;
    int threshold_ = 0;
    std::vector<uint8_t> gray_;
    std::vector<uint8_t> chroma_;
    std::vector<uint8_t> yellow_;
    std::vector<uint8_t> white_;
    std::vector<uint8_t> mask_;
    std::vector<uint8_t> tmp_;
    std::vector<int> labels_;
    std::vector<int> stack_;
    std::vector<Box> boxes_;
    std::vector<Box> yellow_boxes_;
};

// Draws an unfilled rectangle of colour (r, g, b) into a BGRx frame, clipped.
void drawBox(uint8_t* data, int width, int height, int stride, const Box& box, int thickness,
             uint8_t r, uint8_t g, uint8_t b);

inline void drawYellowBox(uint8_t* data, int width, int height, int stride, const Box& box,
                          int thickness) {
    drawBox(data, width, height, stride, box, thickness, 255, 255, 0);
}

inline void drawMagentaBox(uint8_t* data, int width, int height, int stride, const Box& box,
                           int thickness) {
    drawBox(data, width, height, stride, box, thickness, 255, 0, 255);
}

}  // namespace vision
