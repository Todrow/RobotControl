// Marker detector on synthetic frames: dark maze, white strips with black
// marker text, yellow squares.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "vision/tape_detector.h"

namespace {

int failures = 0;
#define CHECK(cond)                                                       \
    do {                                                                  \
        if (!(cond)) {                                                    \
            std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
            ++failures;                                                   \
        }                                                                 \
    } while (0)

struct Frame {
    int w, h, stride;
    std::vector<uint8_t> px;
    Frame(int width, int height, int pad = 0)
        : w(width), h(height), stride(width * 4 + pad), px(static_cast<size_t>(stride) * height, 0) {
        // Black maze with sensor noise, 10..50.
        unsigned seed = 12345;
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                seed = seed * 1103515245u + 12345u;
                set(x, y, static_cast<uint8_t>(10 + (seed >> 16) % 41));
            }
    }
    void set(int x, int y, uint8_t v) {
        if (x < 0 || y < 0 || x >= w || y >= h) return;
        uint8_t* p = &px[static_cast<size_t>(y) * stride + static_cast<size_t>(x) * 4];
        p[0] = p[1] = p[2] = v;
        p[3] = 255;
    }
    void rect(int x0, int y0, int rw, int rh, uint8_t v) {
        for (int y = y0; y < y0 + rh; ++y)
            for (int x = x0; x < x0 + rw; ++x) set(x, y, v);
    }
    void setRgb(int x, int y, uint8_t r, uint8_t g, uint8_t b) {
        if (x < 0 || y < 0 || x >= w || y >= h) return;
        uint8_t* p = &px[static_cast<size_t>(y) * stride + static_cast<size_t>(x) * 4];
        p[0] = b;
        p[1] = g;
        p[2] = r;
        p[3] = 255;
    }
    void rectRgb(int x0, int y0, int rw, int rh, uint8_t r, uint8_t g, uint8_t b) {
        for (int y = y0; y < y0 + rh; ++y)
            for (int x = x0; x < x0 + rw; ++x) setRgb(x, y, r, g, b);
    }
    const uint8_t* at(int x, int y) const { return &px[static_cast<size_t>(y) * stride + static_cast<size_t>(x) * 4]; }
};

// White strip with handwritten-ish black letters inside.
void tapeWithText(Frame& f, int x, int y, int w, int h) {
    f.rect(x, y, w, h, 225);
    const int letters = 6;
    for (int i = 0; i < letters; ++i) {
        const int lx = x + 10 + i * (w - 20) / letters;
        f.rect(lx, y + h / 4, 3, h / 2, 15);              // stem
        f.rect(lx, y + h / 4, (w - 20) / letters - 6, 3, 15);  // bar
    }
}

bool close(int a, int b, int tol) { return std::abs(a - b) <= tol; }

void singleTape() {
    Frame f(640, 360);
    tapeWithText(f, 100, 150, 220, 50);
    vision::TapeDetector d;
    const auto& boxes = d.detectBgrx(f.px.data(), f.w, f.h, f.stride);
    CHECK(boxes.size() == 1);
    if (boxes.size() == 1) {
        CHECK(close(boxes[0].x, 100, 6));
        CHECK(close(boxes[0].y, 150, 6));
        CHECK(close(boxes[0].w, 220, 10));
        CHECK(close(boxes[0].h, 50, 10));
    }
}

void textCutsStrip() {
    Frame f(640, 360);
    f.rect(100, 100, 300, 40, 230);
    f.rect(240, 100, 6, 40, 10);  // a stroke across the whole strip
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).size() == 1);
}

void twoTapes() {
    Frame f(640, 360);
    tapeWithText(f, 40, 40, 160, 40);
    tapeWithText(f, 380, 250, 200, 60);
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).size() == 2);
}

void darkFrame() {
    Frame f(640, 360);
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).empty());
}

void smallGlare() {
    Frame f(640, 360);
    f.rect(300, 200, 4, 4, 255);
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).empty());
}

// The robot's --video-source test pattern: a ~40 px ball, the smallest
// thing that should still be outlined at 1280x720.
void smallBall() {
    Frame f(1280, 720);
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x)
            if ((x - 640) * (x - 640) + (y - 360) * (y - 360) <= 20 * 20) f.set(x, y, 255);
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).size() == 1);
}

void overexposed() {
    Frame f(640, 360);
    f.rect(0, 0, 640, 360, 250);
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).empty());
}

void rotatedStrip() {
    Frame f(640, 360);
    const float a = 30.0f * 3.14159265f / 180.0f, c = std::cos(a), s = std::sin(a);
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            const float dx = x - 320.0f, dy = y - 180.0f;
            const float u = dx * c + dy * s, v = -dx * s + dy * c;
            if (std::fabs(u) < 110 && std::fabs(v) < 18) f.set(x, y, 220);
        }
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).size() == 1);
}

void edgeAndPaddedStride() {
    Frame f(320, 180, 64);  // the reduced-quality stream, padded rows
    f.rect(0, 120, 90, 30, 235);  // strip cut off by the left frame edge
    vision::TapeDetector d;
    const auto& boxes = d.detectBgrx(f.px.data(), f.w, f.h, f.stride);
    CHECK(boxes.size() == 1);
    if (!boxes.empty()) CHECK(boxes[0].x == 0);
}

void grayInput() {
    std::vector<uint8_t> g(640 * 360, 30);
    for (int y = 50; y < 90; ++y)
        for (int x = 50; x < 250; ++x) g[static_cast<size_t>(y) * 640 + x] = 220;
    vision::TapeDetector d;
    CHECK(d.detectGray(g.data(), 640, 360, 640).size() == 1);
}

void yellowSquare() {
    Frame f(640, 360);
    f.rectRgb(300, 120, 70, 70, 235, 205, 30);
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).empty());  // not white tape
    CHECK(d.yellowBoxes().size() == 1);
    if (d.yellowBoxes().size() == 1) {
        CHECK(close(d.yellowBoxes()[0].x, 300, 6));
        CHECK(close(d.yellowBoxes()[0].w, 70, 10));
    }
}

void dimYellowSquare() {  // ochre under poor light
    Frame f(640, 360);
    f.rectRgb(100, 100, 60, 60, 125, 105, 20);
    vision::TapeDetector d;
    d.detectBgrx(f.px.data(), f.w, f.h, f.stride);
    CHECK(d.yellowBoxes().size() == 1);
}

void rotatedYellowSquare() {
    Frame f(640, 360);
    const float a = 30.0f * 3.14159265f / 180.0f, c = std::cos(a), s = std::sin(a);
    for (int y = 0; y < f.h; ++y)
        for (int x = 0; x < f.w; ++x) {
            const float dx = x - 320.0f, dy = y - 180.0f;
            if (std::fabs(dx * c + dy * s) < 35 && std::fabs(-dx * s + dy * c) < 35)
                f.setRgb(x, y, 240, 220, 40);
        }
    vision::TapeDetector d;
    d.detectBgrx(f.px.data(), f.w, f.h, f.stride);
    CHECK(d.yellowBoxes().size() == 1);
}

void notYellowSquares() {
    Frame f(640, 360);
    f.rectRgb(40, 40, 300, 25, 235, 205, 30);    // long yellow strip: not a square
    f.rectRgb(400, 200, 60, 60, 220, 40, 30);    // red square
    f.rectRgb(500, 60, 60, 60, 40, 200, 60);     // green square
    f.rectRgb(100, 250, 60, 60, 60, 80, 220);    // blue square
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).empty());
    CHECK(d.yellowBoxes().empty());
}

void tapeAndSquareTogether() {
    Frame f(640, 360);
    tapeWithText(f, 40, 60, 220, 45);
    f.rectRgb(420, 200, 70, 70, 235, 205, 30);
    f.rectRgb(520, 200, 70, 70, 235, 205, 30);  // second square nearby stays separate
    vision::TapeDetector d;
    CHECK(d.detectBgrx(f.px.data(), f.w, f.h, f.stride).size() == 1);
    CHECK(d.yellowBoxes().size() == 2);
}

void yellowOff() {
    Frame f(640, 360);
    f.rectRgb(300, 120, 70, 70, 235, 205, 30);
    vision::TapeDetectorOptions options;
    options.detect_yellow = false;
    vision::TapeDetector d(options);
    d.detectBgrx(f.px.data(), f.w, f.h, f.stride);
    CHECK(d.yellowBoxes().empty());
}

void drawing() {
    Frame f(100, 60);
    f.rect(0, 0, 100, 60, 0);
    vision::drawYellowBox(f.px.data(), f.w, f.h, f.stride, {10, 10, 30, 20}, 2);
    CHECK(f.at(10, 10)[0] == 0 && f.at(10, 10)[1] == 255 && f.at(10, 10)[2] == 255);
    CHECK(f.at(39, 29)[1] == 255 && f.at(39, 29)[2] == 255);  // bottom-right corner
    CHECK(f.at(20, 20)[1] == 0);  // interior untouched
    CHECK(f.at(41, 10)[1] == 0);  // outside untouched
    // Clipping: partly and wholly outside the frame must not write out of bounds.
    vision::drawYellowBox(f.px.data(), f.w, f.h, f.stride, {-20, -20, 200, 200}, 3);
    vision::drawYellowBox(f.px.data(), f.w, f.h, f.stride, {500, 500, 10, 10}, 3);
    CHECK(f.at(0, 30)[1] == 255);
    CHECK(f.at(50, 30)[1] == 0);
    vision::drawMagentaBox(f.px.data(), f.w, f.h, f.stride, {60, 40, 20, 10}, 1);
    CHECK(f.at(60, 40)[0] == 255 && f.at(60, 40)[1] == 0 && f.at(60, 40)[2] == 255);
}

}  // namespace

int main() {
    singleTape();
    textCutsStrip();
    twoTapes();
    darkFrame();
    smallGlare();
    smallBall();
    overexposed();
    rotatedStrip();
    edgeAndPaddedStride();
    grayInput();
    yellowSquare();
    dimYellowSquare();
    rotatedYellowSquare();
    notYellowSquares();
    tapeAndSquareTogether();
    yellowOff();
    drawing();
    if (failures) {
        std::fprintf(stderr, "Tape detector tests failed: %d check(s)\n", failures);
        return 1;
    }
    std::printf("Tape detector tests passed\n");
    return 0;
}
