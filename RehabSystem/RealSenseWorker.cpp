#include "RealSenseWorker.h"

#include <QDebug>

RealSenseWorker::RealSenseWorker(QObject* parent) : QObject(parent)
{
}

RealSenseWorker::~RealSenseWorker()
{
    stopCapture();
}

// Public API
void RealSenseWorker::setDeviceSerial(const QString& serial)
{
    // Must be called before startCapture(); no lock needed.
    m_serial = serial;
}

void RealSenseWorker::startCapture()
{
    if (m_running.exchange(true))
        return; // already running

    m_thread = std::thread(&RealSenseWorker::run, this);
}

void RealSenseWorker::stopCapture()
{
    m_running.store(false, std::memory_order_relaxed);
    if (m_thread.joinable())
        m_thread.join();
}


// Pipeline initialization
bool RealSenseWorker::initPipeline(rs2::pipeline& pipe, rs2::align& /*aligner*/)
{
    rs2::context ctx;
    auto devices = ctx.query_devices();

    if (devices.size() == 0)
    {
        emit errorOccurred("No Intel RealSense device detected.", /*isFatal=*/true);
        return false;
    }

    // Auto-select first device when no serial is pinned.
    if (m_serial.isEmpty())
    {
        auto dev = devices[0];
        m_serial = QString::fromStdString(dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER));
        qDebug() << "[RealSense] Auto-selected device:" << m_serial;
    }

    rs2::config cfg;
    cfg.enable_device(m_serial.toStdString());
    cfg.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_RGB8, 30);
    cfg.enable_stream(RS2_STREAM_DEPTH, 640, 480, RS2_FORMAT_Z16, 30);

    try
    {
        pipe.start(cfg);
    }
    catch (const rs2::error& e)
    {
        emit errorOccurred(QString("Failed to start pipeline: %1").arg(e.what()), /*isFatal=*/true);
        return false;
    }

    return true;
}

// Per-frame processing
bool RealSenseWorker::processFrameset(rs2::frameset& aligned)
{
    // Validate both streams arrived.
    rs2::video_frame colorFrame = aligned.get_color_frame();
    rs2::depth_frame depthFrame = aligned.get_depth_frame();

    if (!colorFrame || !depthFrame)
    {
        emit errorOccurred("Incomplete frameset – skipping frame.", /*isFatal=*/false);
        return false;
    }

    // Apply depth post-processing
    depthFrame = m_depthFilter.process(depthFrame);
    if (!depthFrame)
    {
        emit errorOccurred("Depth filter returned null frame – skipping.", /*isFatal=*/false);
        return false;
    }

    // Build colour QImage.  deep copy so ownership transfers safely across the queued signal boundary.
    QImage colorImg(
        static_cast<const uchar*>(colorFrame.get_data()),
        colorFrame.get_width(),
        colorFrame.get_height(),
        QImage::Format_RGB888);

    emit frameReady(colorImg.copy(), aligned.get_timestamp(), depthFrame);
    emit depthFrameReady(buildDepthViz(depthFrame));

    return true;
}

// Depth visualisation
QImage RealSenseWorker::buildDepthViz(const rs2::depth_frame& depth)
{
    const int w = depth.get_width();
    const int h = depth.get_height();
    const auto* data = static_cast<const uint16_t*>(depth.get_data());

    QImage img(w, h, QImage::Format_Grayscale8);
    for (int y = 0; y < h; ++y)
    {
        uchar* line = img.scanLine(y);
        const uint16_t* row = data + y * w;
        for (int x = 0; x < w; ++x)
            line[x] = static_cast<uchar>(qMin(row[x] / 16, 255));
    }
    return img;
}

// Main capture loop 
void RealSenseWorker::run()
{
    rs2::pipeline pipe;
    rs2::align alignToColor(RS2_STREAM_COLOR);

    if (!initPipeline(pipe, alignToColor))
    {
        m_running.store(false, std::memory_order_relaxed);
        return;
    }

    qDebug() << "[RealSense] Pipeline started on device:" << m_serial;

    while (m_running.load(std::memory_order_relaxed))
    {
        // Wait for the next frameset
        rs2::frameset raw;
        try
        {
            raw = pipe.wait_for_frames(kFrameTimeoutMs);
        }
        catch (const rs2::error& e)
        {
            emit errorOccurred(QString("wait_for_frames error: %1").arg(e.what()), /*isFatal=*/false);
            continue;
        }

        // Align depth → colour space
        rs2::frameset aligned;
        try
        {
            aligned = alignToColor.process(raw);
        }
        catch (const rs2::error& e)
        {
            emit errorOccurred(QString("Alignment error: %1").arg(e.what()), /*isFatal=*/false);
            continue;
        }
        catch (const std::exception& e)
        {
            emit errorOccurred(QString("Processing block error (skipping frame): %1").arg(e.what()), /*isFatal=*/false);
            continue;
        }

        if (!aligned)
        {
            emit errorOccurred("Alignment returned null frameset – skipping frame.", /*isFatal=*/false);
            continue;
        }

        // Extract, filter, and emit
        try
        {
            processFrameset(aligned);
        }
        catch (const std::exception& e)
        {
            emit errorOccurred(QString("Frame processing error: %1").arg(e.what()), /*isFatal=*/false);
        }
    }

    // Clean shutdown
    try
    {
        pipe.stop();
    }
    catch (const rs2::error& e)
    {
        qWarning() << "[RealSense] Error during pipeline stop:" << e.what();
    }

    qDebug() << "[RealSense] Capture loop exited cleanly.";
}