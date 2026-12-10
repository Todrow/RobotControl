#pragma once
#include <QWidget>
#include <atomic>
#include <gst/gst.h>

#include "../vision/tape_detector.h"
class QTimer;

// RTP/H264 over UDP -> decoded straight into a native Qt widget via
// GstVideoOverlay, so no frame ever crosses into Qt's paint path.
//
// Between the decoder and the sink each frame passes a pad probe that finds
// bright yellow objects on a white background and draws magenta boxes around
// them into the frame itself (on the laptop; the robot only streams). White
// tape boxes (yellow) are available too but off by default, see tape_detector.h. Drawing into the frame rather than into a Qt widget is
// deliberate: the sink owns a native window, and nothing Qt paints can sit
// transparently on top of it.
class VideoReceiver : public QObject {
    Q_OBJECT

public:
    explicit VideoReceiver(QObject* parent = nullptr);
    ~VideoReceiver() override;

    bool start(quint16 port, WId window);
    void stop();
    bool running() const { return pipeline_ != nullptr; }
    void setRenderRect(int width, int height);

    // Thread-safe; takes effect on the next frame.
    void setTapeDetection(bool enabled) { detect_tape_.store(enabled); }
    bool tapeDetection() const { return detect_tape_.load(); }

private:
    static GstBusSyncReply busSync(GstBus* bus, GstMessage* msg, gpointer user_data);
    // Runs on the GStreamer streaming thread, once per decoded frame.
    static GstPadProbeReturn markTape(GstPad* pad, GstPadProbeInfo* info, gpointer user_data);

    std::atomic<bool> detect_tape_{true};
    vision::TapeDetector detector_;  // streaming thread only

    GstElement* pipeline_ = nullptr;
    GstElement* sink_ = nullptr;
    guintptr window_ = 0;
    QTimer* bus_timer_ = nullptr;
};
