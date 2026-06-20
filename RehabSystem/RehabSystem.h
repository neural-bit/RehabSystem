#pragma once

#include <QtWidgets/QMainWindow>
#include <QAction>
#include <QLabel>
#include <QTimer>
#include <QToolBar>
#include <QSplitter>
#include <QThread>
#include <QCloseEvent>
#include <QDoubleSpinBox>
#include <QSlider>
#include <QComboBox>
#include <QProgressBar>
#include <QGroupBox>
#include <QPushButton>
#include <QSpinBox>
#include <QLCDNumber>
#include <Qt3DExtras/Qt3DWindow>
#include <Qt3DExtras/QOrbitCameraController>
#include <Qt3DRender/QCamera>

#include "Scene3D.h"
#include "RealSenseWorker.h"
#include "PoseEstimator.h"
#include "PoseOverlayWidget.h"

// Rehab task 
struct RehabTask
{
    QString name;           // e.g. "Elbow Flexion"
    QString side;           // "Left" | "Right"
    int     targetReps;     // goal repetitions
    int     completedReps;  // reps performed this session
    float   rangeGoalDeg;   // minimum arc (degrees) that counts as one rep
};

class RehabSystem : public QMainWindow
{
    Q_OBJECT

public:
    explicit RehabSystem(QWidget* parent = nullptr);
    ~RehabSystem();

private slots:
    void onTimerTick();
    void onCameraFrame(QImage colorImg, double timestamp, rs2::depth_frame depthFrame);
    void onCameraError(QString msg, bool isFatal);

    // VMA controls
    void onGainChanged(double value);
    void onImpairedHandChanged(int index);

    // Task panel
    void onStartSession();
    void onResetSession();

private:
    void startCamera();
    void stopCamera();

    void buildControlPanel();   // right-side panel
    void buildTaskList();
    void updateTaskPanel();
    void detectRepetitions();

    // Amplify pose keypoints
    PoseKeypoints amplifyPose(const PoseKeypoints& raw) const;

    // Returns elbow angle (degrees) 
    float elbowAngle(const ArmKeypoints& arm) const;

protected:
    
    // Widgets
    PoseOverlayWidget* m_poseView = nullptr;
    Scene3D* m_scene = nullptr;
    Qt3DExtras::Qt3DWindow* m_view3d = nullptr;
    QTimer* m_timer = nullptr;
    QLabel* m_statusLabel = nullptr;

    // Control panel
    QWidget* m_controlPanel = nullptr;

    // VMA 
    QDoubleSpinBox* m_gainSpinBox = nullptr;
    QSlider* m_gainSlider = nullptr; 
    QComboBox* m_handSelector = nullptr;
    QLabel* m_gainDisplay = nullptr;

    // Session 
    QPushButton* m_startBtn = nullptr;
    QPushButton* m_resetBtn = nullptr;
    QLCDNumber* m_sessionTimer = nullptr; 
    QTimer* m_sessionClock = nullptr;
    int m_sessionSeconds = 0;

    // Task list
    QWidget* m_taskListWidget = nullptr;
    struct TaskRow
    {
        QLabel* nameLabel = nullptr;
        QLabel* sideLabel = nullptr;
        QLabel* repLabel = nullptr;
        QProgressBar* repBar = nullptr;
        QProgressBar* rangeBar = nullptr;
    };
    QVector<TaskRow> m_taskRows;

    // Camera
    RealSenseWorker* m_rsWorker = nullptr;
    QThread* m_rsThread = nullptr;
    PoseEstimator m_poseEstimator;

    // Pose / VMA state
    PoseKeypoints m_latestPose;
    PoseKeypoints m_smoothedPose;
    PoseKeypoints m_amplifiedPose; 

    static constexpr float kAlpha = 0.3f;

    float m_gainFactor = 1.5f;
    bool m_leftImpaired = true;

    // Rep detection state
    bool m_repArmExtended = false;
    float m_currentRangeDeg = 0.f;

    // Task protocol
    QVector<RehabTask> m_tasks;
    int m_activeTask = 0;
    bool m_sessionRunning = false;

    // Other vars
    bool m_shuttingDown = false;
};