#include "PoseEstimator.h"
#include <cstring>

PoseEstimator::PoseEstimator()
{
}

bool PoseEstimator::initialize()
{
    try
    {
        m_sessionOptions.SetIntraOpNumThreads(4);
        m_sessionOptions.SetGraphOptimizationLevel(
            GraphOptimizationLevel::ORT_ENABLE_ALL);

        m_session = std::make_unique<Ort::Session>(
            m_env,
            L"../model/model.onnx",
            m_sessionOptions);

        return true;
    }
    catch (const Ort::Exception& e)
    {
        std::exception(e.what());
        return false;
    }
}

// Run MoveNet inference, return all 17 raw 2D keypoints
static std::vector<Keypoint2D> runMoveNet(Ort::Session* session, const QImage& image, int modelSize)
{
    std::vector<Keypoint2D> kps(17);
    if (!session || image.isNull()) return kps;

    try
    {
        QImage resized = image
            .convertToFormat(QImage::Format_RGB888)
            .scaled(modelSize, modelSize,
                Qt::IgnoreAspectRatio,
                Qt::SmoothTransformation);

        const int total = modelSize * modelSize * 3;
        std::vector<int32_t> inputData;
        inputData.reserve(total);

        for (int y = 0; y < modelSize; ++y)
        {
            const uchar* line = resized.constScanLine(y);
            for (int x = 0; x < modelSize * 3; ++x)
                inputData.push_back(static_cast<int32_t>(line[x]));
        }

        std::vector<int64_t> shape = { 1, modelSize, modelSize, 3 };
        Ort::MemoryInfo memInfo =
            Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

        auto tensor = Ort::Value::CreateTensor<int32_t>(
            memInfo, inputData.data(), inputData.size(),
            shape.data(), shape.size());

        const char* inNames[] = { "input" };
        const char* outNames[] = { "output_0" };

        auto outputs = session->Run(Ort::RunOptions{ nullptr },
            inNames, &tensor, 1,
            outNames, 1);

        // output shape: [1, 1, 17, 3]  ->  (y_norm, x_norm, conf)
        const float* data = outputs[0].GetTensorData<float>();
        for (int k = 0; k < 17; ++k)
        {
            kps[k].y = data[k * 3 + 0] * image.height();
            kps[k].x = data[k * 3 + 1] * image.width();
            kps[k].confidence = data[k * 3 + 2];
        }
    }
    catch (const Ort::Exception& e)
    {
        std::string errorMsg = std::string("MoveNet Inference Failed: ") + e.what();
        throw std::runtime_error(errorMsg);
    }
    return kps;
}

// Sample depth at a keypoint pixel — median of a 5×5 patch
static float sampleDepth(const rs2::depth_frame& depthFrame, const Keypoint2D& kp, int colorW, int colorH)
{
    if (!depthFrame) return 0.f;

    try
    {
        const int dw = depthFrame.get_width();
        const int dh = depthFrame.get_height();

        float scaleX = (float)dw / (float)colorW;
        float scaleY = (float)dh / (float)colorH;

        int cx = (int)(kp.x * scaleX);
        int cy = (int)(kp.y * scaleY);

        const int HALF = 2;
        std::vector<float> samples;
        samples.reserve(25);

        for (int dy = -HALF; dy <= HALF; ++dy)
        {
            for (int dx = -HALF; dx <= HALF; ++dx)
            {
                int px = cx + dx;
                int py = cy + dy;
                if (px < 0 || py < 0 || px >= dw || py >= dh) continue;
                float d = depthFrame.get_distance(px, py);
                if (d > 0.1f && d < 8.0f)
                    samples.push_back(d);
            }
        }

        if (samples.empty()) return 0.f;

        std::nth_element(samples.begin(),
            samples.begin() + samples.size() / 2,
            samples.end());
        return samples[samples.size() / 2];
    }
    catch (const std::exception& e)
    {
        std::string errorMsg = std::string("PoseEstimator depth sample error: ") + e.what();
        throw std::runtime_error(errorMsg);
        return 0.f;
    }
}

// Build ArmKeypoints from raw detections + depth
static ArmKeypoints buildArm(const std::vector<Keypoint2D>& raw, int shoulderIdx, int elbowIdx, int wristIdx,
    const rs2::depth_frame& depthFrame, int colorW, int colorH)
{
    const float confThresh = 0.25f;
    ArmKeypoints arm;

    auto lift = [&](int idx) -> std::optional<Keypoint3D>
        {
            const Keypoint2D& kp = raw[idx];
            if (kp.confidence < confThresh) return std::nullopt;
            Keypoint3D kp3d;
            kp3d.x = kp.x;
            kp3d.y = kp.y;
            kp3d.confidence = kp.confidence;
            kp3d.z = sampleDepth(depthFrame, kp, colorW, colorH);
            return kp3d;
        };

    arm.shoulder = lift(shoulderIdx);
    arm.elbow = lift(elbowIdx);
    arm.wrist = lift(wristIdx);
    return arm;
}


PoseKeypoints PoseEstimator::processFrame(const QImage& colorImage, const rs2::depth_frame& depthFrame)
{
    auto raw = runMoveNet(m_session.get(), colorImage, MODEL_SIZE);
    int w = colorImage.width();
    int h = colorImage.height();

    PoseKeypoints result;
    result.right = buildArm(raw, KP_RIGHT_SHOULDER, KP_RIGHT_ELBOW, KP_RIGHT_WRIST, depthFrame, w, h);
    result.left = buildArm(raw, KP_LEFT_SHOULDER, KP_LEFT_ELBOW, KP_LEFT_WRIST, depthFrame, w, h);
    return result;
}

// Depth-less fallback
PoseKeypoints PoseEstimator::processFrame(const QImage& image)
{
    rs2::depth_frame nullFrame(nullptr);
    return processFrame(image, nullFrame);
}
