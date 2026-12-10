#include "video_receiver.h"

#include <QDebug>
#include <QTimer>
#include <algorithm>
#include <gst/video/video.h>
#include <gst/video/videooverlay.h>

namespace {

// A named sink we can hand the window to up front is more reliable than
// autovideosink, whose real sink only appears once the pipeline is running.
const char* pickSink() {
    for (const char* name : {"d3d11videosink", "d3d12videosink", "glimagesink"}) {
        if (GstElementFactory* factory = gst_element_factory_find(name)) {
            gst_object_unref(factory);
            return name;
        }
    }
    return "autovideosink";
}

}  // namespace

VideoReceiver::VideoReceiver(QObject* parent) : QObject(parent) {
    bus_timer_ = new QTimer(this);
    connect(bus_timer_, &QTimer::timeout, this, [this] {
        if (!pipeline_) return;
        GstBus* bus = gst_element_get_bus(pipeline_);
        while (GstMessage* message = gst_bus_pop_filtered(
                   bus, static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_WARNING))) {
            GError* error = nullptr;
            gchar* debug = nullptr;
            if (GST_MESSAGE_TYPE(message) == GST_MESSAGE_ERROR)
                gst_message_parse_error(message, &error, &debug);
            else
                gst_message_parse_warning(message, &error, &debug);
            qWarning() << "video:" << (error ? error->message : "unknown error")
                       << (debug ? debug : "");
            if (error) g_error_free(error);
            g_free(debug);
            gst_message_unref(message);
        }
        gst_object_unref(bus);
    });
}

VideoReceiver::~VideoReceiver() { stop(); }

GstBusSyncReply VideoReceiver::busSync(GstBus*, GstMessage* msg, gpointer user_data) {
    auto* self = static_cast<VideoReceiver*>(user_data);
    // Fallback for sinks that only ask for the handle once they are running
    // (autovideosink): the question comes from the streaming thread and must be
    // answered here, before the sink creates a window of its own.
    if (gst_is_video_overlay_prepare_window_handle_message(msg) && self->window_) {
        gst_video_overlay_set_window_handle(GST_VIDEO_OVERLAY(GST_MESSAGE_SRC(msg)), self->window_);
        gst_message_unref(msg);
        return GST_BUS_DROP;
    }
    return GST_BUS_PASS;
}

bool VideoReceiver::start(quint16 port, WId window) {
    stop();
    window_ = (guintptr)window;  // WId is an integer on some Qt builds, HWND on others

    // The tape marker needs plain BGRx frames in system memory; the second
    // videoconvert hands the sink whatever format it prefers, as before.
    const QString source =
        QStringLiteral(
            "udpsrc port=%1 caps=\"application/x-rtp,media=(string)video,"
            "clock-rate=(int)90000,encoding-name=(string)H264,payload=(int)96\" ! "
            "rtpjitterbuffer latency=100 ! rtph264depay ! h264parse ! decodebin ! ")
            .arg(port);
    const QString sink = QStringLiteral("%1 name=vsink sync=false").arg(QString::fromLatin1(pickSink()));
    const QString with_vision = source +
        QStringLiteral("videoconvert ! video/x-raw,format=BGRx ! identity name=vision ! videoconvert ! ") + sink;
    const QString plain = source + QStringLiteral("videoconvert ! ") + sink;

    GError* err = nullptr;
    pipeline_ = gst_parse_launch(with_vision.toUtf8().constData(), &err);
    if (!pipeline_ || err) {
        // Never lose the picture over the marker: fall back to the old pipeline.
        qWarning() << "video: tape marker unavailable:" << (err ? err->message : "unknown");
        if (err) g_error_free(err);
        err = nullptr;
        if (pipeline_) gst_object_unref(pipeline_);
        pipeline_ = gst_parse_launch(plain.toUtf8().constData(), &err);
    }
    if (!pipeline_ || err) {
        qWarning() << "video: pipeline error:" << (err ? err->message : "unknown");
        if (err) g_error_free(err);
        stop();
        return false;
    }

    if (GstElement* vision = gst_bin_get_by_name(GST_BIN(pipeline_), "vision")) {
        if (GstPad* pad = gst_element_get_static_pad(vision, "src")) {
            gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_BUFFER, &VideoReceiver::markTape, this, nullptr);
            gst_object_unref(pad);
        }
        gst_object_unref(vision);
    }

    sink_ = gst_bin_get_by_name(GST_BIN(pipeline_), "vsink");
    if (sink_) {
        // Scale to fit: the picture grows until one side meets the window edge,
        // keeping its aspect ratio, and is centred over the rest. This is the
        // sink default, but the pipeline picks between several sinks, so pin it.
        if (g_object_class_find_property(G_OBJECT_GET_CLASS(sink_), "force-aspect-ratio"))
            g_object_set(sink_, "force-aspect-ratio", TRUE, nullptr);
        if (GST_IS_VIDEO_OVERLAY(sink_)) {
            gst_video_overlay_set_window_handle(GST_VIDEO_OVERLAY(sink_), window_);
        }
    }

    GstBus* bus = gst_element_get_bus(pipeline_);
    gst_bus_set_sync_handler(bus, &VideoReceiver::busSync, this, nullptr);
    gst_object_unref(bus);

    if (gst_element_set_state(pipeline_, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
        qWarning() << "video: failed to start pipeline";
        stop();
        return false;
    }
    bus_timer_->start(250);
    return true;
}

GstPadProbeReturn VideoReceiver::markTape(GstPad* pad, GstPadProbeInfo* info, gpointer user_data) {
    auto* self = static_cast<VideoReceiver*>(user_data);
    if (!self->detect_tape_.load()) return GST_PAD_PROBE_OK;

    GstCaps* caps = gst_pad_get_current_caps(pad);
    if (!caps) return GST_PAD_PROBE_OK;
    GstVideoInfo video_info;
    const bool known = gst_video_info_from_caps(&video_info, caps);
    gst_caps_unref(caps);
    if (!known || GST_VIDEO_INFO_FORMAT(&video_info) != GST_VIDEO_FORMAT_BGRx) return GST_PAD_PROBE_OK;

    // Draw into our own copy if anyone else still holds this buffer.
    GstBuffer* buffer = gst_buffer_make_writable(GST_PAD_PROBE_INFO_BUFFER(info));
    GST_PAD_PROBE_INFO_DATA(info) = buffer;

    GstVideoFrame frame;
    if (!gst_video_frame_map(&frame, &video_info, buffer, GST_MAP_READWRITE)) return GST_PAD_PROBE_OK;
    auto* data = static_cast<uint8_t*>(GST_VIDEO_FRAME_PLANE_DATA(&frame, 0));
    const int width = GST_VIDEO_FRAME_WIDTH(&frame);
    const int height = GST_VIDEO_FRAME_HEIGHT(&frame);
    const int stride = GST_VIDEO_FRAME_PLANE_STRIDE(&frame, 0);
    const int thickness = std::max(2, width / 320);  // ~4 px at 1280, 2 px at 640
    // Bright yellow on white -> magenta frame (yellow on yellow would be
    // invisible). White tape -> yellow frame, only if detect_tape is enabled.
    for (const vision::Box& box : self->detector_.detectBgrx(data, width, height, stride))
        vision::drawYellowBox(data, width, height, stride, box, thickness);
    for (const vision::Box& box : self->detector_.yellowBoxes())
        vision::drawMagentaBox(data, width, height, stride, box, thickness);
    gst_video_frame_unmap(&frame);
    return GST_PAD_PROBE_OK;
}

void VideoReceiver::setRenderRect(int width, int height) {
    if (!sink_ || !GST_IS_VIDEO_OVERLAY(sink_) || width <= 0 || height <= 0) return;
    GstVideoOverlay* overlay = GST_VIDEO_OVERLAY(sink_);
    gst_video_overlay_set_render_rectangle(overlay, 0, 0, width, height);
    gst_video_overlay_expose(overlay);
}

void VideoReceiver::stop() {
    bus_timer_->stop();
    if (!pipeline_) return;
    gst_element_set_state(pipeline_, GST_STATE_NULL);
    if (sink_) {
        gst_object_unref(sink_);
        sink_ = nullptr;
    }
    gst_object_unref(pipeline_);
    pipeline_ = nullptr;
}
