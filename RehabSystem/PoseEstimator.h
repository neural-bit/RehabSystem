#pragma once
#include <onnxruntime_cxx_api.h>
#include <QImage>
#include <optional>
#include <vector>
#include <librealsense2/rs.hpp>

// 2D keypoint from MoveNet (image pixels + confidence)
struct Keypoint2D
{
    float x = 0.f, y = 0.f, confidence = 0.f;
};


// 3D keypoint: image pixel position + metric depth (metres)
struct Keypoint3D
{
    float x = 0.f, y = 0.f;   // image pixels
    float z = 0.f;            // depth in metres (0 = unknown)
    float confidence = 0.f;
};

// Keypoints for one arm
struct ArmKeypoints
{
    std::optional<Keypoint3D> shoulder;
    std::optional<Keypoint3D> elbow;
    std::optional<Keypoint3D> wrist;
};

// Both arms
struct PoseKeypoints
{
    ArmKeypoints right;   // subject's right arm
    ArmKeypoints left;    // subject's left arm
};


class PoseEstimator 
{
public:
    PoseEstimator();
    bool initialize();

    // Run MoveNet on colorImage, then lift to 3D using the aligned depthFrame
    PoseKeypoints processFrame(const QImage& colorImage, const rs2::depth_frame& depthFrame);

    // Overload without depth (z = 0)
    PoseKeypoints processFrame(const QImage& image);

private:
    Ort::Env m_env{ ORT_LOGGING_LEVEL_WARNING, "PoseEstimator" };
    Ort::SessionOptions   m_sessionOptions;
    std::unique_ptr<Ort::Session> m_session;

    static constexpr int MODEL_SIZE = 192;

    // MoveNet COCO keypoint indices
    static constexpr int KP_RIGHT_SHOULDER = 6;
    static constexpr int KP_RIGHT_ELBOW = 8;
    static constexpr int KP_RIGHT_WRIST = 10;
    static constexpr int KP_LEFT_SHOULDER = 5;
    static constexpr int KP_LEFT_ELBOW = 7;
    static constexpr int KP_LEFT_WRIST = 9;
};
