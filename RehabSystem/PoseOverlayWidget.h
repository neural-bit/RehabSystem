#pragma once

#include <QWidget>
#include <QImage>
#include <QPainter>
#include <QPen>
#include "PoseEstimator.h"

// Shows the color feed with 2D pose keypoints for both arms drawn on top.
class PoseOverlayWidget : public QWidget
{
    Q_OBJECT

public:
    explicit PoseOverlayWidget(QWidget* parent = nullptr) : QWidget(parent)
    {
        setMinimumSize(320, 240);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        QPalette pal = palette();
        pal.setColor(QPalette::Window, Qt::black);
        setPalette(pal);
        setAutoFillBackground(true);
    }

public slots:
    // Accept the full pose so we can draw both arms
    void updateFrame(const QImage& image, const PoseKeypoints& pose)
    {
        m_image = image;
        m_pose = pose;
        update();
    }

    // Convenience overload — right arm only (kept for compatibility)
    void updateFrame(const QImage& image, const ArmKeypoints& rightArm)
    {
        m_image = image;
        m_pose.right = rightArm;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter p(this);
        p.setRenderHint(QPainter::SmoothPixmapTransform);

        if (m_image.isNull())
        {
            p.setPen(Qt::gray);
            p.drawText(rect(), Qt::AlignCenter, "Waiting for camera…");
            return;
        }

        QImage scaled = m_image.scaled(size(), Qt::KeepAspectRatio, Qt::SmoothTransformation);
        QRect destRect(0, 0, scaled.width(), scaled.height());
        destRect.moveCenter(rect().center());
        p.drawImage(destRect, scaled);

        float sx = (float)scaled.width() / m_image.width();
        float sy = (float)scaled.height() / m_image.height();
        float ox = destRect.left();
        float oy = destRect.top();

        auto toScreen = [&](float ix, float iy) -> QPointF {
            return QPointF(ox + ix * sx, oy + iy * sy);
            };

        // Draw one arm with the given colors
        auto drawArm = [&](const ArmKeypoints& arm,
            QColor boneColor, QColor kpColor, const QString& side)
            {
                QPen bonePen(boneColor, 3);
                QPen kpPen(kpColor, 2);

                p.setPen(bonePen);
                if (arm.shoulder && arm.elbow)
                    p.drawLine(toScreen(arm.shoulder->x, arm.shoulder->y),
                        toScreen(arm.elbow->x, arm.elbow->y));
                if (arm.elbow && arm.wrist)
                    p.drawLine(toScreen(arm.elbow->x, arm.elbow->y),
                        toScreen(arm.wrist->x, arm.wrist->y));

                auto drawKp = [&](const std::optional<Keypoint3D>& kp, const QString& label)
                    {
                        if (!kp) return;
                        QPointF pt = toScreen(kp->x, kp->y);
                        p.setPen(kpPen);
                        p.setBrush(QColor(kpColor.red(), kpColor.green(), kpColor.blue(), 180));
                        p.drawEllipse(pt, 7.0, 7.0);
                        p.setPen(Qt::white);
                        p.setBrush(Qt::NoBrush);
                        QString text = side + " " + label;
                        if (kp->z > 0.f)
                            text += QString(" %1m").arg((double)kp->z, 0, 'f', 2);
                        p.drawText(pt + QPointF(9, 4), text);
                    };

                drawKp(arm.shoulder, "Shoulder");
                drawKp(arm.elbow, "Elbow");
                drawKp(arm.wrist, "Wrist");
            };

        // Right arm: green bones, red keypoints
        drawArm(m_pose.right, QColor(0, 220, 120), QColor(255, 80, 80), "R");

        // Left arm:  cyan bones, orange keypoints
        drawArm(m_pose.left, QColor(0, 180, 255), QColor(255, 160, 0), "L");
    }

private:
    QImage m_image;
    PoseKeypoints m_pose;
};
