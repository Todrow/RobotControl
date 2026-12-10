#include "tape_detector.h"

#include <algorithm>
#include <array>

namespace vision {
namespace {

// Otsu's threshold over a 256-bin histogram: the level that best separates
// dark maze from bright tape. Returns 0 for an empty histogram.
int otsu(const std::array<uint32_t, 256>& hist, uint32_t total) {
    if (total == 0) return 0;
    double sum_all = 0.0;
    for (int i = 0; i < 256; ++i) sum_all += static_cast<double>(i) * hist[i];
    double sum_dark = 0.0;
    uint32_t count_dark = 0;
    double best = -1.0;
    int best_t = 0;
    for (int t = 0; t < 256; ++t) {
        count_dark += hist[t];
        if (count_dark == 0) continue;
        const uint32_t count_bright = total - count_dark;
        if (count_bright == 0) break;
        sum_dark += static_cast<double>(t) * hist[t];
        const double mean_dark = sum_dark / count_dark;
        const double mean_bright = (sum_all - sum_dark) / count_bright;
        const double diff = mean_dark - mean_bright;
        const double between = static_cast<double>(count_dark) * count_bright * diff * diff;
        if (between > best) {
            best = between;
            best_t = t;
        }
    }
    return best_t;
}

bool near(const Box& a, const Box& b, int gap) {
    return a.x <= b.x + b.w + gap && b.x <= a.x + a.w + gap &&
           a.y <= b.y + b.h + gap && b.y <= a.y + a.h + gap;
}

Box unite(const Box& a, const Box& b) {
    const int x0 = std::min(a.x, b.x), y0 = std::min(a.y, b.y);
    const int x1 = std::max(a.x + a.w, b.x + b.w), y1 = std::max(a.y + a.h, b.y + b.h);
    return {x0, y0, x1 - x0, y1 - y0};
}

struct Rgb {
    unsigned r, g, b;
};

// Hue in degrees 0..359 (-1 for grey), saturation 0..255, value 0..255.
void hsv(const Rgb& c, int& hue, int& sat, int& val) {
    const int r = static_cast<int>(c.r), g = static_cast<int>(c.g), b = static_cast<int>(c.b);
    const int mx = std::max({r, g, b}), mn = std::min({r, g, b}), d = mx - mn;
    val = mx;
    sat = mx > 0 ? d * 255 / mx : 0;
    if (d == 0) {
        hue = -1;
        return;
    }
    int h;
    if (mx == r) h = 60 * (g - b) / d;
    else if (mx == g) h = 120 + 60 * (b - r) / d;
    else h = 240 + 60 * (r - g) / d;
    hue = (h + 360) % 360;
}

}  // namespace

template <typename Pixel>
void TapeDetector::downscale(int width, int height, Pixel pixel) {
    work_w_ = std::max(1, std::min(options_.work_width, width));
    work_h_ = std::max(1, static_cast<int>(static_cast<long long>(height) * work_w_ / width));
    const size_t n = static_cast<size_t>(work_w_) * work_h_;
    gray_.assign(n, 0);
    chroma_.assign(n, 0);
    yellow_.assign(n, 0);
    white_.assign(n, 0);
    for (int wy = 0; wy < work_h_; ++wy) {
        const int y0 = static_cast<int>(static_cast<long long>(wy) * height / work_h_);
        const int y1 = std::max(y0 + 1, static_cast<int>(static_cast<long long>(wy + 1) * height / work_h_));
        // At most ~4 samples per axis: enough to average out noise, cheap at 720p.
        const int ys = std::max(1, (y1 - y0) / 4);
        for (int wx = 0; wx < work_w_; ++wx) {
            const int x0 = static_cast<int>(static_cast<long long>(wx) * width / work_w_);
            const int x1 = std::max(x0 + 1, static_cast<int>(static_cast<long long>(wx + 1) * width / work_w_));
            const int xs = std::max(1, (x1 - x0) / 4);
            unsigned r = 0, g = 0, b = 0, count = 0;
            for (int y = y0; y < y1; y += ys)
                for (int x = x0; x < x1; x += xs) {
                    const Rgb p = pixel(x, y);
                    r += p.r;
                    g += p.g;
                    b += p.b;
                    ++count;
                }
            const Rgb avg{r / count, g / count, b / count};
            const size_t i = static_cast<size_t>(wy) * work_w_ + wx;
            gray_[i] = static_cast<uint8_t>((77u * avg.r + 150u * avg.g + 29u * avg.b) >> 8);  // BT.601
            int hue, sat, val;
            hsv(avg, hue, sat, val);
            chroma_[i] = static_cast<uint8_t>(std::max({avg.r, avg.g, avg.b}) - std::min({avg.r, avg.g, avg.b}));
            yellow_[i] = hue >= options_.yellow_hue_min && hue <= options_.yellow_hue_max &&
                         sat >= options_.yellow_min_saturation && val >= options_.yellow_min_value;
            white_[i] = gray_[i] >= options_.white_bg_min_luma &&
                        chroma_[i] <= options_.white_max_chroma;
        }
    }
}

const std::vector<Box>& TapeDetector::detectBgrx(const uint8_t* data, int width, int height,
                                                 int stride) {
    boxes_.clear();
    yellow_boxes_.clear();
    if (!data || width <= 0 || height <= 0 || stride < width * 4) return boxes_;
    downscale(width, height, [&](int x, int y) -> Rgb {
        const uint8_t* p = data + static_cast<size_t>(y) * stride + static_cast<size_t>(x) * 4;
        return {p[2], p[1], p[0]};  // B G R x in memory
    });
    analyse(width, height);
    return boxes_;
}

const std::vector<Box>& TapeDetector::detectGray(const uint8_t* data, int width, int height,
                                                 int stride) {
    boxes_.clear();
    yellow_boxes_.clear();
    if (!data || width <= 0 || height <= 0 || stride < width) return boxes_;
    downscale(width, height, [&](int x, int y) -> Rgb {
        const unsigned v = data[static_cast<size_t>(y) * stride + x];
        return {v, v, v};  // grey: zero chroma, never yellow
    });
    analyse(width, height);
    return boxes_;
}

// Closing = dilate then erode, 3x3, on mask_. Fills thin marker strokes.
void TapeDetector::close3x3() {
    const int w = work_w_, h = work_h_;
    tmp_.assign(mask_.size(), 0);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            uint8_t v = 0;
            for (int dy = -1; dy <= 1 && !v; ++dy)
                for (int dx = -1; dx <= 1 && !v; ++dx) {
                    const int xx = x + dx, yy = y + dy;
                    if (xx >= 0 && yy >= 0 && xx < w && yy < h) v = mask_[static_cast<size_t>(yy) * w + xx];
                }
            tmp_[static_cast<size_t>(y) * w + x] = v;
        }
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            uint8_t v = 1;
            for (int dy = -1; dy <= 1 && v; ++dy)
                for (int dx = -1; dx <= 1 && v; ++dx) {
                    const int xx = x + dx, yy = y + dy;
                    // Outside the frame counts as set, so edge markers are not eaten.
                    if (xx >= 0 && yy >= 0 && xx < w && yy < h) v = tmp_[static_cast<size_t>(yy) * w + xx];
                }
            mask_[static_cast<size_t>(y) * w + x] = v;
        }
}

// 8-connected components of mask_ with an explicit stack (no recursion),
// in work pixels, filtered by area, size, fill and aspect.
void TapeDetector::components(const Shape& shape, std::vector<Box>& found) {
    const int w = work_w_, h = work_h_;
    const size_t n = static_cast<size_t>(w) * h;
    const int min_area = std::max(12, static_cast<int>(options_.min_area_fraction * n));
    const int max_area = static_cast<int>(options_.max_area_fraction * n);
    labels_.assign(n, 0);
    found.clear();
    int label = 0;
    for (size_t start = 0; start < n; ++start) {
        if (!mask_[start] || labels_[start]) continue;
        ++label;
        int x0 = w, y0 = h, x1 = -1, y1 = -1, area = 0;
        stack_.clear();
        stack_.push_back(static_cast<int>(start));
        labels_[start] = label;
        while (!stack_.empty()) {
            const int idx = stack_.back();
            stack_.pop_back();
            const int x = idx % w, y = idx / w;
            ++area;
            x0 = std::min(x0, x); x1 = std::max(x1, x);
            y0 = std::min(y0, y); y1 = std::max(y1, y);
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    const int xx = x + dx, yy = y + dy;
                    if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
                    const size_t j = static_cast<size_t>(yy) * w + xx;
                    if (mask_[j] && !labels_[j]) {
                        labels_[j] = label;
                        stack_.push_back(static_cast<int>(j));
                    }
                }
        }
        const int bw = x1 - x0 + 1, bh = y1 - y0 + 1;
        if (area < min_area || area > max_area) continue;
        if (bw < options_.min_side || bh < options_.min_side) continue;
        if (static_cast<float>(area) < shape.min_fill * static_cast<float>(bw * bh)) continue;
        if (shape.max_aspect > 0.0f &&
            static_cast<float>(std::max(bw, bh)) > shape.max_aspect * static_cast<float>(std::min(bw, bh)))
            continue;
        found.push_back({x0, y0, bw, bh});
    }
}

// True when the ring around a yellow object (work pixels) is mostly white.
// Other yellow pixels in the ring are skipped: they are the object's own soft
// edge or a neighbouring object, not background. The frame edge is skipped too.
bool TapeDetector::onWhite(const Box& b) const {
    const int w = work_w_, h = work_h_;
    const int m = std::max(2, std::min(b.w, b.h) / 4);
    const int x0 = b.x - m, y0 = b.y - m, x1 = b.x + b.w - 1 + m, y1 = b.y + b.h - 1 + m;
    int white = 0, total = 0;
    for (int y = std::max(0, y0); y <= std::min(h - 1, y1); ++y)
        for (int x = std::max(0, x0); x <= std::min(w - 1, x1); ++x) {
            if (x >= b.x && x < b.x + b.w && y >= b.y && y < b.y + b.h) continue;  // the object
            const size_t i = static_cast<size_t>(y) * w + x;
            if (yellow_[i]) continue;
            ++total;
            white += white_[i];
        }
    return total >= 8 && static_cast<float>(white) >= options_.white_bg_min_fraction * static_cast<float>(total);
}

// Back to full-frame pixels, with a pixel of slack around the marker.
void TapeDetector::toFrame(const std::vector<Box>& work, int width, int height,
                           std::vector<Box>& out) const {
    const int w = work_w_, h = work_h_;
    for (const Box& b : work) {
        Box o;
        o.x = std::max(0, static_cast<int>(static_cast<long long>(b.x) * width / w) - 1);
        o.y = std::max(0, static_cast<int>(static_cast<long long>(b.y) * height / h) - 1);
        const int xe = static_cast<int>(static_cast<long long>(b.x + b.w) * width / w) + 1;
        const int ye = static_cast<int>(static_cast<long long>(b.y + b.h) * height / h) + 1;
        o.w = std::min(width, xe) - o.x;
        o.h = std::min(height, ye) - o.y;
        out.push_back(o);
    }
}

void TapeDetector::analyse(int width, int height) {
    const size_t n = static_cast<size_t>(work_w_) * work_h_;

    std::vector<Box> found;

    // White tape: bright and not coloured. Off by default.
    std::array<uint32_t, 256> hist{};
    for (uint8_t v : gray_) ++hist[v];
    threshold_ = std::max(otsu(hist, static_cast<uint32_t>(n)), options_.min_threshold);
    if (options_.detect_tape) {
        mask_.assign(n, 0);
        for (size_t i = 0; i < n; ++i)
            mask_[i] = gray_[i] > threshold_ && chroma_[i] <= options_.white_max_chroma ? 1 : 0;
        close3x3();
        components({options_.min_fill, 0.0f}, found);

        // A strip cut in two by a word is still one strip.
        const int gap = std::max(1, static_cast<int>(options_.merge_gap_fraction * work_w_));
        for (bool merged = true; merged;) {
            merged = false;
            for (size_t i = 0; i < found.size() && !merged; ++i)
                for (size_t j = i + 1; j < found.size(); ++j)
                    if (near(found[i], found[j], gap)) {
                        found[i] = unite(found[i], found[j]);
                        found.erase(found.begin() + static_cast<long>(j));
                        merged = true;
                        break;
                    }
        }
        toFrame(found, width, height, boxes_);
    }

    // Bright yellow objects on white. Not merged: two side by side stay two.
    if (!options_.detect_yellow) return;
    mask_.assign(yellow_.begin(), yellow_.end());
    close3x3();
    components({options_.square_min_fill, options_.square_max_aspect}, found);
    if (options_.require_white_background)
        found.erase(std::remove_if(found.begin(), found.end(),
                                   [this](const Box& b) { return !onWhite(b); }),
                    found.end());
    toFrame(found, width, height, yellow_boxes_);
}

void drawBox(uint8_t* data, int width, int height, int stride, const Box& box, int thickness,
             uint8_t r, uint8_t g, uint8_t b) {
    if (!data || thickness <= 0) return;
    const int x0 = std::max(0, box.x), y0 = std::max(0, box.y);
    const int x1 = std::min(width, box.x + box.w), y1 = std::min(height, box.y + box.h);
    if (x0 >= x1 || y0 >= y1) return;
    const auto paint = [&](int xa, int ya, int xb, int yb) {
        xa = std::max(xa, x0); ya = std::max(ya, y0);
        xb = std::min(xb, x1); yb = std::min(yb, y1);
        for (int y = ya; y < yb; ++y) {
            uint8_t* p = data + static_cast<size_t>(y) * stride + static_cast<size_t>(xa) * 4;
            for (int x = xa; x < xb; ++x, p += 4) {
                p[0] = b;
                p[1] = g;
                p[2] = r;
            }
        }
    };
    paint(x0, y0, x1, y0 + thickness);  // top
    paint(x0, y1 - thickness, x1, y1);  // bottom
    paint(x0, y0, x0 + thickness, y1);  // left
    paint(x1 - thickness, y0, x1, y1);  // right
}

}  // namespace vision
