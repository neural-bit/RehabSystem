#pragma once

#include <QObject>
#include <QImage>
#include <QString>
#include <atomic>
#include <thread>
#include <librealsense2/rs.hpp>
#include "DepthFilter.h"


class RealSenseWorker : public QObject
{
    Q_OBJECT

public:
    explicit RealSenseWorker(QObject* parent = nullptr);
    ~RealSenseWorker();

    void setDeviceSerial(const QString& serial);
    void startCapture();
    void stopCapture();
    bool isRunning() const { return m_running.load(std::memory_order_relaxed); }

signals:
    void frameReady(QImage colorImg, double timestamp, rs2::depth_frame depthFrame);
    void depthFrameReady(QImage depthImg);
    void errorOccurred(QString message, bool isFatal);

private:
    void run();
    bool initPipeline(rs2::pipeline& pipe, rs2::align& aligner);
    bool processFrameset(rs2::frameset& aligned);
    static QImage buildDepthViz(const rs2::depth_frame& depth);

    // State
    std::atomic<bool> m_running{ false };
    QString           m_serial;          // empty → auto-select first device
    std::thread       m_thread;
    DepthFilter       m_depthFilter;

    // Pipeline timeout per wait_for_frames() call (ms).
    static constexpr unsigned int kFrameTimeoutMs = 5000;
};
