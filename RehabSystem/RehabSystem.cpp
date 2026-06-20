#include "RehabSystem.h"

#include <Qt3DCore/QEntity>
#include <Qt3DExtras/Qt3DWindow>
#include <Qt3DExtras/QOrbitCameraController>
#include <Qt3DExtras/QForwardRenderer>
#include <QDebug>
#include <QSplitter>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QFormLayout>
#include <QStatusBar>
#include <QLabel>
#include <QFrame>
#include <QScrollArea>
#include <QFont>
#include <QtMath>
#include <QGroupBox>
#include <QSizePolicy>

// Pose smoothing

static void smoothKp(std::optional<Keypoint3D>& current, const std::optional<Keypoint3D>& next, float alpha)
{
    if (!next)    return;
    if (!current) { current = next; return; }

    current->x = current->x * (1.f - alpha) + next->x * alpha;
    current->y = current->y * (1.f - alpha) + next->y * alpha;
    current->z = current->z * (1.f - alpha) + next->z * alpha;
    current->confidence = next->confidence;
}

static void smoothArm(ArmKeypoints& cur, const ArmKeypoints& next, float alpha)
{
    smoothKp(cur.shoulder, next.shoulder, alpha);
    smoothKp(cur.elbow, next.elbow, alpha);
    smoothKp(cur.wrist, next.wrist, alpha);
}

// VMA — amplify one arm around its shoulder origin
static ArmKeypoints amplifyArm(const ArmKeypoints& arm, float gain)
{
    if (!arm.shoulder) return arm;

    ArmKeypoints out = arm;
    const float sx = arm.shoulder->x;
    const float sy = arm.shoulder->y;
    const float sz = arm.shoulder->z;

    auto amplifyKp = [&](std::optional<Keypoint3D>& kp)
        {
            if (!kp) return;
            kp->x = sx + (kp->x - sx) * gain;
            kp->y = sy + (kp->y - sy) * gain;
            kp->z = sz + (kp->z - sz) * gain;
        };

    amplifyKp(out.elbow);
    amplifyKp(out.wrist);
    return out;
}

// Elbow angle (degrees) via dot-product of upper/lower-arm vectors
static float calcElbowAngle(const ArmKeypoints& arm)
{
    if (!arm.shoulder || !arm.elbow || !arm.wrist) return 0.f;

    const QVector3D s(arm.shoulder->x, arm.shoulder->y, arm.shoulder->z);
    const QVector3D e(arm.elbow->x, arm.elbow->y, arm.elbow->z);
    const QVector3D w(arm.wrist->x, arm.wrist->y, arm.wrist->z);

    QVector3D upper = (e - s).normalized();
    QVector3D lower = (w - e).normalized();

    float dot = QVector3D::dotProduct(upper, lower);
    dot = qBound(-1.f, dot, 1.f);
    float angle = qRadiansToDegrees(qAcos(dot));
    return angle; // 0° = fully extended, 180° = fully flexed (or vice-versa per coordinate)
}

// Construction
RehabSystem::RehabSystem(QWidget* parent) : QMainWindow(parent)
{
    setWindowTitle("Rehab System — Visual Movement Amplification");
    setWindowState(Qt::WindowMaximized);

    // Central splitter → [PoseView | 3D avatar | Control panel]
    auto* splitter = new QSplitter(Qt::Horizontal, this);
    splitter->setHandleWidth(4);

    // Pose overlay
    m_poseView = new PoseOverlayWidget(this);
    splitter->addWidget(m_poseView);

    // 3D avatar
    m_view3d = new Qt3DExtras::Qt3DWindow();
	m_view3d->defaultFrameGraph()->setClearColor(QColor(30, 30, 30));
    auto* container = QWidget::createWindowContainer(m_view3d, this);
    container->setMinimumSize(400, 300);
    container->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    splitter->addWidget(container);

    // Control panel
    buildControlPanel();
    splitter->addWidget(m_controlPanel);

    splitter->setStretchFactor(0, 3);  // pose view
    splitter->setStretchFactor(1, 3);  // 3D avatar
    splitter->setStretchFactor(2, 2);  // control panel

    setCentralWidget(splitter);

    // Status bar
    m_statusLabel = new QLabel("Initializing…", this);
    statusBar()->addPermanentWidget(m_statusLabel);

    // 3D scene
    auto* rootEntity = new Qt3DCore::QEntity();
    m_scene = new Scene3D(rootEntity);
    m_view3d->setRootEntity(rootEntity);

    auto* camera = m_view3d->camera();
    camera->lens()->setPerspectiveProjection(45.f, 16.f / 9.f, 1.f, 10000.f);
    camera->setPosition(QVector3D(0.f, 120.f, 350.f));
    camera->setViewCenter(QVector3D(0.f, 100.f, 0.f));
    camera->setUpVector(QVector3D(0.f, 1.f, 0.f));

    auto* camCtrl = new Qt3DExtras::QOrbitCameraController(rootEntity);
    camCtrl->setCamera(camera);
    camCtrl->setLinearSpeed(200.f);
    camCtrl->setLookSpeed(180.f);

    // Pose estimator
    if (!m_poseEstimator.initialize())
        m_statusLabel->setText("MoveNet model not found.");

    // Task protocol
    buildTaskList();
    updateTaskPanel();

    // Camera worker
    startCamera();

    // Avatar update timer ~60 fps
    m_timer = new QTimer(this);
    connect(m_timer, &QTimer::timeout, this, &RehabSystem::onTimerTick);
    m_timer->start(16);
}

// Destruction
RehabSystem::~RehabSystem()
{
    stopCamera();
    m_scene = nullptr;
    if (m_view3d)
    {
        m_view3d->destroy();
        m_view3d = nullptr;
    }
}

// Constructs the right side control
void RehabSystem::buildControlPanel()
{
    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scroll->setMinimumWidth(300);
    scroll->setMaximumWidth(420);

    m_controlPanel = scroll;

    auto* inner = new QWidget();
    scroll->setWidget(inner);

    auto* rootLayout = new QVBoxLayout(inner);
    rootLayout->setSpacing(12);
    rootLayout->setContentsMargins(10, 10, 10, 10);

    // Visual Movement Amplification
    auto* vmaGroup = new QGroupBox("Visual Movement Amplification (VMA)");
    auto* vmaLayout = new QVBoxLayout(vmaGroup);
    vmaLayout->setSpacing(8);

    // Large gain 
    m_gainDisplay = new QLabel("×1.50", vmaGroup);
    {
        QFont f = m_gainDisplay->font();
        f.setPointSize(28);
        f.setBold(true);
        m_gainDisplay->setFont(f);
        m_gainDisplay->setAlignment(Qt::AlignCenter);
        m_gainDisplay->setStyleSheet(
            "color: #4fc3f7;"
            "background: #202124;"
            "border-radius: 6px;"
            "padding: 6px;");
    }
    vmaLayout->addWidget(m_gainDisplay);

    // Spin box + label row
    auto* gainRow = new QHBoxLayout();
    gainRow->addWidget(new QLabel("Gain factor:", vmaGroup));
    m_gainSpinBox = new QDoubleSpinBox(vmaGroup);
    m_gainSpinBox->setRange(1.0, 5.0);
    m_gainSpinBox->setSingleStep(0.1);
    m_gainSpinBox->setDecimals(2);
    m_gainSpinBox->setValue(m_gainFactor);
    m_gainSpinBox->setToolTip(
        "Multiplies avatar joint displacement relative to the shoulder.\n"
        "1.0 = real movement; 2.0 = doubled visual feedback.");
    gainRow->addWidget(m_gainSpinBox);
    vmaLayout->addLayout(gainRow);

    // Slider
    m_gainSlider = new QSlider(Qt::Horizontal, vmaGroup);
    m_gainSlider->setRange(10, 50);
    m_gainSlider->setValue(static_cast<int>(m_gainFactor * 10));
    m_gainSlider->setTickInterval(5);
    m_gainSlider->setTickPosition(QSlider::TicksBelow);

    // Slider tick labels
    auto* tickRow = new QHBoxLayout();
    tickRow->addWidget(new QLabel("1×"));
    tickRow->addStretch();
    tickRow->addWidget(new QLabel("2×"));
    tickRow->addStretch();
    tickRow->addWidget(new QLabel("3×"));
    tickRow->addStretch();
    tickRow->addWidget(new QLabel("4×"));
    tickRow->addStretch();
    tickRow->addWidget(new QLabel("5×"));

    vmaLayout->addWidget(m_gainSlider);
    vmaLayout->addLayout(tickRow);

    // Connections
    connect(m_gainSpinBox, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this, &RehabSystem::onGainChanged);
    connect(m_gainSlider, &QSlider::valueChanged, this, [this](int v)
        {
            double gain = v / 10.0;
            if (qAbs(gain - m_gainSpinBox->value()) > 0.009)
            {
                m_gainSpinBox->blockSignals(true);
                m_gainSpinBox->setValue(gain);
                m_gainSpinBox->blockSignals(false);
                onGainChanged(gain);
            }
        });

    // Impaired hand selector
    auto* handRow = new QHBoxLayout();
    handRow->addWidget(new QLabel("Impaired hand:", vmaGroup));
    m_handSelector = new QComboBox(vmaGroup);
    m_handSelector->addItem("Left");
    m_handSelector->addItem("Right");
    m_handSelector->setCurrentIndex(m_leftImpaired ? 0 : 1);
    m_handSelector->setToolTip("Only the impaired side is amplified.\n The healthy side renders at 1× (real movement).");
    handRow->addWidget(m_handSelector);
    connect(m_handSelector, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RehabSystem::onImpairedHandChanged);
    vmaLayout->addLayout(handRow);

    rootLayout->addWidget(vmaGroup);

    // Live Range of Motion
    auto* romGroup = new QGroupBox("Live Elbow Range-of-Motion");
    auto* romLayout = new QVBoxLayout(romGroup);

    auto* romBarLabel = new QLabel("Elbow angle (0° = extended)", romGroup);
    romLayout->addWidget(romBarLabel);

    // Reference to the live bar
    auto* liveRomBar = new QProgressBar(romGroup);
    liveRomBar->setRange(0, 180);
    liveRomBar->setValue(0);
    liveRomBar->setTextVisible(true);
    liveRomBar->setFormat("%v°");
    liveRomBar->setStyleSheet(
        "QProgressBar::chunk { background: qlineargradient(x1:0, x2:1,"
        " stop:0 #43a047, stop:1 #1b5e20); }");
    romLayout->addWidget(liveRomBar);

    liveRomBar->setObjectName("liveRomBar");

    rootLayout->addWidget(romGroup);

    // Session control
    auto* sessionGroup = new QGroupBox("Session");
    auto* sessionLayout = new QVBoxLayout(sessionGroup);

    auto* clockRow = new QHBoxLayout();
    clockRow->addWidget(new QLabel("Elapsed:"));
    m_sessionTimer = new QLCDNumber(6, sessionGroup);  // MM:SS
    m_sessionTimer->setSegmentStyle(QLCDNumber::Flat);
    m_sessionTimer->display("00:00");
    m_sessionTimer->setMinimumHeight(40);
    clockRow->addWidget(m_sessionTimer, 1);
    sessionLayout->addLayout(clockRow);

    auto* btnRow = new QHBoxLayout();
    m_startBtn = new QPushButton("▶  Start", sessionGroup);
    m_startBtn->setStyleSheet(
        "QPushButton { background:#00acc1; color:white; border-radius:4px;"
        " padding:6px 16px; font-weight:bold; }"
        "QPushButton:hover { background:#0097a7; }");
    m_resetBtn = new QPushButton("↺  Reset", sessionGroup);
    m_resetBtn->setStyleSheet(
        "QPushButton { background:#e57373; color:white; border-radius:4px;"
        " padding:6px 16px; font-weight:bold; }"
        "QPushButton:hover { background:#ef5350; }");
    btnRow->addWidget(m_startBtn);
    btnRow->addWidget(m_resetBtn);
    sessionLayout->addLayout(btnRow);

    connect(m_startBtn, &QPushButton::clicked, this, &RehabSystem::onStartSession);
    connect(m_resetBtn, &QPushButton::clicked, this, &RehabSystem::onResetSession);

    // Session clock ticker
    m_sessionClock = new QTimer(this);
    m_sessionClock->setInterval(1000);
    connect(m_sessionClock, &QTimer::timeout, this, [this]()
        {
            ++m_sessionSeconds;
            int mm = m_sessionSeconds / 60;
            int ss = m_sessionSeconds % 60;
            m_sessionTimer->display(QString("%1:%2")
                .arg(mm, 2, 10, QChar('0'))
                .arg(ss, 2, 10, QChar('0')));
        });

    rootLayout->addWidget(sessionGroup);

    // Task list
    auto* taskGroup = new QGroupBox("Exercise Tasks");
    auto* taskLayout = new QVBoxLayout(taskGroup);

    m_taskListWidget = new QWidget(taskGroup);
    taskLayout->addWidget(m_taskListWidget);

    rootLayout->addWidget(taskGroup);

    rootLayout->addStretch();
}

// Default rehab protocol
void RehabSystem::buildTaskList()
{
    QString impaired = m_leftImpaired ? "Left" : "Right";
    QString healthy = m_leftImpaired ? "Right" : "Left";

    m_tasks = {
        { "Elbow Flexion",          impaired, 10, 0, 100.f },
        { "Elbow Extension",        impaired, 10, 0, 100.f },
        { "Shoulder Abduction",     impaired,  8, 0,  60.f },
        { "Wrist Circles (warm-up)", impaired, 12, 0,  30.f },
        { "Mirror — Elbow Flexion", healthy,  10, 0, 100.f },
    };
}

// Rebuilds task rows in m_taskListWidget
void RehabSystem::updateTaskPanel()
{
    // Clear old rows
    qDeleteAll(m_taskListWidget->children());
    m_taskRows.clear();
    delete m_taskListWidget->layout();

    auto* layout = new QVBoxLayout(m_taskListWidget);
    layout->setSpacing(10);

    for (int i = 0; i < m_tasks.size(); ++i)
    {
        const RehabTask& t = m_tasks[i];

        auto* frame = new QFrame(m_taskListWidget);
        frame->setFrameShape(QFrame::StyledPanel);
        frame->setStyleSheet(i == m_activeTask
            ? "QFrame { border: 2px solid #4fc3f7; border-radius:6px; background:#1a2a3a; }"
            : "QFrame { border: 1px solid #2a3a4a; border-radius:6px; background:#141e28; }");

        auto* fl = new QGridLayout(frame);
        fl->setSpacing(4);
        fl->setContentsMargins(8, 6, 8, 6);

        // Row 0: task name + side badge
        auto* nameLabel = new QLabel(t.name, frame);
        QFont nf = nameLabel->font();
        nf.setBold(true);
        nameLabel->setFont(nf);
        nameLabel->setStyleSheet(i == m_activeTask
            ? "color: #e0f7fa;"
            : "color: #8899aa;");

        auto* sideLabel = new QLabel(t.side, frame);
        sideLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        sideLabel->setStyleSheet(t.side == "Left"
            ? "color:#0d1117; background:#ef5350; border-radius:4px; padding:2px 6px; font-weight:bold;"
            : "color:#0d1117; background:#4fc3f7; border-radius:4px; padding:2px 6px; font-weight:bold;");

        fl->addWidget(nameLabel, 0, 0);
        fl->addWidget(sideLabel, 0, 1);

        // Row 1: reps counter
        auto* repsKeyLabel = new QLabel("Reps:", frame);
        repsKeyLabel->setStyleSheet("color: #546e7a;");
        fl->addWidget(repsKeyLabel, 1, 0);

        auto* repLabel = new QLabel(
            QString("%1 / %2").arg(t.completedReps).arg(t.targetReps), frame);
        repLabel->setAlignment(Qt::AlignRight);
        repLabel->setStyleSheet("color: #b0bec5;");
        fl->addWidget(repLabel, 1, 1);

        // Row 2: rep progress bar
        auto* repBar = new QProgressBar(frame);
        repBar->setRange(0, t.targetReps);
        repBar->setValue(t.completedReps);
        repBar->setTextVisible(false);
        repBar->setFixedHeight(10);
        repBar->setStyleSheet(
            "QProgressBar { border-radius:5px; background:#1e2d3d; border: none; }"
            "QProgressBar::chunk { border-radius:5px; background:"
            "  qlineargradient(x1:0,x2:1, stop:0 #26c6da, stop:1 #00838f); }");
        fl->addWidget(repBar, 2, 0, 1, 2);

        // Row 3: live ROM bar (active task only)
        auto* rangeBar = new QProgressBar(frame);
        rangeBar->setRange(0, 180);
        rangeBar->setValue(0);
        rangeBar->setTextVisible(true);
        rangeBar->setFormat("Range: %v°");
        rangeBar->setFixedHeight(14);
        rangeBar->setStyleSheet(
            "QProgressBar { border-radius:5px; background:#1e2d3d; border: none;"
            "  color: #b0bec5; font-size: 10px; }"
            "QProgressBar::chunk { border-radius:5px; background:"
            "  qlineargradient(x1:0,x2:1, stop:0 #ffa726, stop:1 #e65100); }");
        rangeBar->setVisible(i == m_activeTask);
        fl->addWidget(rangeBar, 3, 0, 1, 2);

        layout->addWidget(frame);

        TaskRow row;
        row.nameLabel = nameLabel;
        row.sideLabel = sideLabel;
        row.repLabel = repLabel;
        row.repBar = repBar;
        row.rangeBar = rangeBar;
        m_taskRows.append(row);
    }
}

// Camera lifecycle
void RehabSystem::startCamera()
{
    m_rsThread = new QThread(this);
    m_rsWorker = new RealSenseWorker();
    m_rsWorker->moveToThread(m_rsThread);

    connect(m_rsThread, &QThread::started, m_rsWorker, &RealSenseWorker::startCapture);
    connect(m_rsWorker, &RealSenseWorker::frameReady, this, &RehabSystem::onCameraFrame, Qt::QueuedConnection);
    connect(m_rsWorker, &RealSenseWorker::errorOccurred, this, &RehabSystem::onCameraError, Qt::QueuedConnection);

    m_rsThread->start();
    m_statusLabel->setText("Camera: connecting…");
}

void RehabSystem::stopCamera()
{
    m_shuttingDown = true;

    if (m_timer)
        m_timer->stop();

    if (m_rsWorker)
    {
        QMetaObject::invokeMethod(m_rsWorker, &RealSenseWorker::stopCapture,
            Qt::BlockingQueuedConnection);
    }

    if (m_rsThread)
    {
        m_rsThread->quit();
        m_rsThread->wait();
        delete m_rsWorker;  m_rsWorker = nullptr;
        delete m_rsThread;  m_rsThread = nullptr;
    }
}

// Apply gain only to the impaired arm
PoseKeypoints RehabSystem::amplifyPose(const PoseKeypoints& raw) const
{
    PoseKeypoints out = raw;

    if (m_leftImpaired)
        out.left = amplifyArm(raw.left, m_gainFactor);
    else
        out.right = amplifyArm(raw.right, m_gainFactor);

    return out;
}

// Simple angle-threshold counter
void RehabSystem::detectRepetitions()
{
    if (!m_sessionRunning || m_activeTask >= m_tasks.size()) return;

    RehabTask& task = m_tasks[m_activeTask];

    // Choose the arm that matches the active task's side
    const ArmKeypoints& arm = (task.side == "Left")
        ? m_smoothedPose.left
        : m_smoothedPose.right;

    m_currentRangeDeg = calcElbowAngle(arm);

    // Hysteresis: flexion detected when angle > rangeGoalDeg,
    // rep counted on return below threshold/2.
    const float highThresh = task.rangeGoalDeg;
    const float lowThresh = highThresh * 0.35f;

    if (!m_repArmExtended && m_currentRangeDeg > highThresh)
    {
        m_repArmExtended = true;
    }
    else if (m_repArmExtended && m_currentRangeDeg < lowThresh)
    {
        m_repArmExtended = false;
        ++task.completedReps;

        // Advance to next task when target reached
        if (task.completedReps >= task.targetReps)
        {
            if (m_activeTask + 1 < m_tasks.size())
            {
                ++m_activeTask;
                m_repArmExtended = false;
            }
        }

        updateTaskPanel();
    }
}

// Camera frames
void RehabSystem::onCameraFrame(QImage colorImg, double /*timestamp*/, rs2::depth_frame depthFrame)
{
    if (m_shuttingDown || !m_scene) return;

    m_statusLabel->setText("Camera: streaming");

    PoseKeypoints kps = m_poseEstimator.processFrame(colorImg, depthFrame);

    smoothArm(m_smoothedPose.right, kps.right, kAlpha);
    smoothArm(m_smoothedPose.left, kps.left, kAlpha);

    m_latestPose = m_smoothedPose;
    m_amplifiedPose = amplifyPose(m_smoothedPose);

    detectRepetitions();

    // Overlay shows the real (un-amplified) skeleton for honest feedback
    m_poseView->updateFrame(colorImg, kps);
}

// Timer tick  (avatar update + UI refresh)
void RehabSystem::onTimerTick()
{
    if (m_shuttingDown || !m_scene) return;

    // Drive the avatar with the amplified pose
    m_scene->updatePose(m_amplifiedPose);

    // Update the live range bar in the active task row
    if (m_activeTask < m_taskRows.size())
    {
        auto& row = m_taskRows[m_activeTask];
        if (row.rangeBar)
            row.rangeBar->setValue(static_cast<int>(m_currentRangeDeg));
    }

    // Update the global live ROM bar (found by object name)
    if (auto* liveBar = m_controlPanel->findChild<QProgressBar*>("liveRomBar"))
        liveBar->setValue(static_cast<int>(m_currentRangeDeg));
}

// Camera errors
void RehabSystem::onCameraError(QString msg, bool isFatal)
{
    if (isFatal)
    {
        m_statusLabel->setText("Camera error: " + msg);
        qCritical() << "[Camera] Fatal:" << msg;
    }
    else
    {
        qWarning() << "[Camera] Non-fatal:" << msg;
    }
}

// VMA controls
void RehabSystem::onGainChanged(double value)
{
    m_gainFactor = static_cast<float>(value);

    // Sync slider without re-triggering
    m_gainSlider->blockSignals(true);
    m_gainSlider->setValue(static_cast<int>(value * 10));
    m_gainSlider->blockSignals(false);

    // Update large display
    m_gainDisplay->setText(QString("×%1").arg(value, 0, 'f', 2));
}

void RehabSystem::onImpairedHandChanged(int index)
{
    m_leftImpaired = (index == 0);  // 0 = Left, 1 = Right

    // Rebuild the task list so side labels update
    buildTaskList();
    updateTaskPanel();
}

// Session
void RehabSystem::onStartSession()
{
    if (!m_sessionRunning)
    {
        m_sessionRunning = true;
        m_sessionClock->start();
        m_startBtn->setText("⏸  Pause");
        m_startBtn->setStyleSheet(
            "QPushButton { background:#e57373; color:white; border-radius:4px;"
            " padding:6px 16px; font-weight:bold; }"
            "QPushButton:hover { background:#ef5350; }");
    }
    else
    {
        m_sessionRunning = false;
        m_sessionClock->stop();
        m_startBtn->setText("▶  Resume");
        m_startBtn->setStyleSheet(
            "QPushButton { background:#00acc1; color:white; border-radius:4px;"
            " padding:6px 16px; font-weight:bold; }"
            "QPushButton:hover { background:#0097a7; }");
    }
}

void RehabSystem::onResetSession()
{
    m_sessionRunning = false;
    m_sessionClock->stop();
    m_sessionSeconds = 0;
    m_sessionTimer->display("00:00");

    m_activeTask = 0;
    m_repArmExtended = false;

    buildTaskList();
    updateTaskPanel();

    m_startBtn->setText("▶  Start");
    m_startBtn->setStyleSheet(
        "QPushButton { background:#00acc1; color:white; border-radius:4px;"
        " padding:6px 16px; font-weight:bold; }"
        "QPushButton:hover { background:#0097a7; }");
}