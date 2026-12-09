#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>

#include <QApplication>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QPalette>
#include <QTextStream>
#include <gst/gst.h>

#include "ui/main_window.h"

namespace {

void configureGstreamerRuntime() {
#ifdef ROBOT_GSTREAMER_RUNTIME_ROOT
    // windeployqt moves the GStreamer DLL next to control.exe. Use the SDK
    // that supplied it so the relocated DLL can still find the video plugins.
    const QDir runtime(QString::fromUtf8(ROBOT_GSTREAMER_RUNTIME_ROOT));
    const QString plugins = runtime.filePath(QStringLiteral("lib/gstreamer-1.0"));
    if (!QDir(plugins).exists()) return;

    const QByteArray bin = QDir::toNativeSeparators(runtime.filePath(QStringLiteral("bin"))).toLocal8Bit();
    qputenv("PATH", bin + ';' + qgetenv("PATH"));
    if (!qEnvironmentVariableIsSet("GST_PLUGIN_SYSTEM_PATH_1_0") &&
        !qEnvironmentVariableIsSet("GST_PLUGIN_SYSTEM_PATH")) {
        qputenv("GST_PLUGIN_SYSTEM_PATH_1_0", QDir::toNativeSeparators(plugins).toLocal8Bit());
    }

    const QString scanner =
        runtime.filePath(QStringLiteral("libexec/gstreamer-1.0/gst-plugin-scanner.exe"));
    if (!qEnvironmentVariableIsSet("GST_PLUGIN_SCANNER_1_0") &&
        !qEnvironmentVariableIsSet("GST_PLUGIN_SCANNER") && QFileInfo::exists(scanner)) {
        qputenv("GST_PLUGIN_SCANNER_1_0", QDir::toNativeSeparators(scanner).toLocal8Bit());
    }
#endif
}

// The app is built without a console, so warnings go next to the executable.
void logToFile(QtMsgType, const QMessageLogContext&, const QString& message) {
    static QFile file(QCoreApplication::applicationDirPath() + QStringLiteral("/control.log"));
    static const bool open = file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text);
    if (!open) return;
    QTextStream(&file) << message << '\n';
    file.flush();
}

}  // namespace

int main(int argc, char* argv[]) {
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return 1;

    configureGstreamerRuntime();
    gst_init(&argc, &argv);
    QApplication app(argc, argv);
    qInstallMessageHandler(logToFile);

    QPalette dark;
    dark.setColor(QPalette::Window, QColor(18, 18, 20));
    dark.setColor(QPalette::WindowText, QColor(228, 228, 232));
    dark.setColor(QPalette::Base, QColor(30, 30, 34));
    dark.setColor(QPalette::Text, QColor(228, 228, 232));
    dark.setColor(QPalette::Button, QColor(40, 40, 46));
    dark.setColor(QPalette::ButtonText, QColor(228, 228, 232));
    app.setPalette(dark);

    int rc = 0;
    {
        MainWindow window;
        window.showMaximized();
        rc = app.exec();
    }  // window destroyed here: threads joined and sockets closed before cleanup

    gst_deinit();
    WSACleanup();
    return rc;
}
