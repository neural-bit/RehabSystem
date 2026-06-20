#pragma once

#include <Qt3DCore/QEntity>
#include <Qt3DCore/QBuffer>
#include <Qt3DExtras/QPhongMaterial>
#include <Qt3DExtras/QCuboidMesh>
#include <QVector>

#include "Skeleton.h"
#include "PoseEstimator.h"

class Scene3D : public Qt3DCore::QEntity
{
    Q_OBJECT

public:
    explicit Scene3D(Qt3DCore::QEntity* parent = nullptr);
    void updatePose(const PoseKeypoints& pose);
    QVector3D boneRestPosition(const QString& boneName) const;

private:
    void buildMeshEntities();
    void applySkinning();
    void retargetArm(const ArmKeypoints& arm, const QString& upperBoneName, const QString& lowerBoneName);

    struct MeshRuntime
    {
        Qt3DCore::QBuffer* vertexBuffer = nullptr;
        int vertCount = 0;
        int meshIndex = 0;
        bool hasNormals = false;
    };

    Skeleton m_skeleton;
    QVector<MeshRuntime> m_runtimes;
    std::vector<QMatrix4x4> m_restLocalTransforms;
};
