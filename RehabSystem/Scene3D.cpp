#include "Scene3D.h"
#include "AssimpLoader.h"

#include <Qt3DCore/QTransform>
#include <Qt3DCore/QGeometry>
#include <Qt3DCore/QAttribute>
#include <Qt3DCore/QBuffer>
#include <Qt3DRender/QGeometryRenderer>
#include <Qt3DRender/QDirectionalLight>
#include <QQuaternion>


Scene3D::Scene3D(Qt3DCore::QEntity* parent) : Qt3DCore::QEntity(parent)
{
    // Lighting
    {
        auto* e = new Qt3DCore::QEntity(this);
        auto* l = new Qt3DRender::QDirectionalLight(e);
        l->setColor(QColor(255, 245, 220));
        l->setIntensity(0.85f);
        l->setWorldDirection(QVector3D(-1.0f, -2.0f, -1.5f).normalized());
        e->addComponent(l);
    }
    {
        auto* e = new Qt3DCore::QEntity(this);
        auto* l = new Qt3DRender::QDirectionalLight(e);
        l->setColor(QColor(180, 210, 255));
        l->setIntensity(0.35f);
        l->setWorldDirection(QVector3D(1.0f, -0.5f, 0.5f).normalized());
        e->addComponent(l);
    }
    {
        auto* e = new Qt3DCore::QEntity(this);
        auto* l = new Qt3DRender::QDirectionalLight(e);
        l->setColor(Qt::white);
        l->setIntensity(0.2f);
        l->setWorldDirection(QVector3D(0.0f, 0.5f, 1.0f).normalized());
        e->addComponent(l);
    }

    // Load FBX
    bool loaded = AssimpLoader::loadModel("../model/Body Block.fbx", m_skeleton);

    if (!loaded || m_skeleton.meshes.empty())
    {
        throw std::runtime_error("FBX failed or has no meshes");
        auto* e = new Qt3DCore::QEntity(this);
        auto* m = new Qt3DExtras::QCuboidMesh();
        auto* mt = new Qt3DExtras::QPhongMaterial();
        auto* t = new Qt3DCore::QTransform();
        mt->setDiffuse(QColor(200, 60, 60));
        mt->setAmbient(QColor(40, 10, 10));
        t->setScale(2.0f);
        e->addComponent(m);
        e->addComponent(mt);
        e->addComponent(t);
        return;
    }

    // Snapshot rest-pose local transforms so we can reset each frame
    m_restLocalTransforms.resize(m_skeleton.bones.size());
    for (int i = 0; i < (int)m_skeleton.bones.size(); ++i)
        m_restLocalTransforms[i] = m_skeleton.bones[i].localTransform;

    buildMeshEntities();
}

QVector3D Scene3D::boneRestPosition(const QString& boneName) const
{
    int idx = m_skeleton.findBone(boneName);
    if (idx < 0)
    {
        return QVector3D(0, 0, 0);
    }
    return m_skeleton.bones[idx].position;
}

void Scene3D::retargetArm(const ArmKeypoints& arm, const QString& upperBoneName, const QString& lowerBoneName)
{
    if (!arm.shoulder || !arm.elbow || !arm.wrist)
        return;

    int upperIdx = m_skeleton.findBone(upperBoneName);
    int lowerIdx = m_skeleton.findBone(lowerBoneName);
    if (upperIdx < 0 || lowerIdx < 0) return;

    // Map Camera/Pixel coordinates to Avatar World Space
    auto camToAvatar = [](const Keypoint3D& a, const Keypoint3D& b) -> QVector3D
        {
            float dx = b.x - a.x;
            float dy = b.y - a.y;
            float dz = b.z - a.z;
            return QVector3D(dx, -dy, -dz).normalized();
        };

    QVector3D targetUpperDir = camToAvatar(*arm.shoulder, *arm.elbow);
    QVector3D targetLowerDir = camToAvatar(*arm.elbow, *arm.wrist);

    // Helper to extract global position of a bone based on CURRENT local transforms
    auto getGlobalPos = [&](int idx) -> QVector3D
        {
            QMatrix4x4 global;
            std::vector<int> chain;
            int cur = idx;
            while (cur >= 0) { chain.push_back(cur); cur = m_skeleton.bones[cur].parentIndex; }
            for (int i = (int)chain.size() - 1; i >= 0; --i)
                global = global * m_skeleton.bones[chain[i]].localTransform;
            return global.column(3).toVector3D();
        };

    // Helper to get the global rotation matrix of a bone's parent (stripping translations)
    auto getParentGlobalRotation = [&](int idx) -> QMatrix4x4
        {
            QMatrix4x4 globalRotation;
            int parentIdx = m_skeleton.bones[idx].parentIndex;
            std::vector<int> chain;
            while (parentIdx >= 0) { chain.push_back(parentIdx); parentIdx = m_skeleton.bones[parentIdx].parentIndex; }
            for (int i = (int)chain.size() - 1; i >= 0; --i)
            {
                QMatrix4x4 localRot = m_skeleton.bones[chain[i]].localTransform;
                localRot.setColumn(3, QVector4D(0, 0, 0, 1)); // Completely strip translation
                globalRotation = globalRotation * localRot;
            }
            return globalRotation;
        };

    // STEP 1: RETARGET UPPER ARM (SHOULDER)

    // Save the original local translation (joint offset) so the bone doesn't detach
    QVector3D upperOriginalTranslation = m_skeleton.bones[upperIdx].localTransform.column(3).toVector3D();

    QVector3D currentShoulderPos = getGlobalPos(upperIdx);
    QVector3D currentElbowPos = getGlobalPos(lowerIdx);
    QVector3D currentUpperDir = (currentElbowPos - currentShoulderPos).normalized();

    QQuaternion worldUpperRot = QQuaternion::rotationTo(currentUpperDir, targetUpperDir);
    QMatrix4x4 worldUpperRotM;
    worldUpperRotM.rotate(worldUpperRot);

    QMatrix4x4 upperParentRotInv = getParentGlobalRotation(upperIdx).inverted();
    QMatrix4x4 localUpperRotM = upperParentRotInv * worldUpperRotM * getParentGlobalRotation(upperIdx);

    // Apply rotation but explicitly force the original translation to stay intact
    m_skeleton.bones[upperIdx].localTransform = localUpperRotM * m_skeleton.bones[upperIdx].localTransform;
    m_skeleton.bones[upperIdx].localTransform.setColumn(3, QVector4D(upperOriginalTranslation, 1.0f));


    // STEP 2: RETARGET FOREARM (ELBOW)
    int lowerChildIdx = -1;
    for (int i = 0; i < (int)m_skeleton.bones.size(); ++i) {
        if (m_skeleton.bones[i].parentIndex == lowerIdx) { lowerChildIdx = i; break; }
    }

    if (lowerChildIdx >= 0)
    {
        // Save the forearm's original local translation relative to the shoulder
        QVector3D lowerOriginalTranslation = m_skeleton.bones[lowerIdx].localTransform.column(3).toVector3D();

        // recalculate positions now that the upper arm has moved
        currentElbowPos = getGlobalPos(lowerIdx);
        QVector3D currentHandPos = getGlobalPos(lowerChildIdx);
        QVector3D currentLowerDir = (currentHandPos - currentElbowPos).normalized();

        QQuaternion worldLowerRot = QQuaternion::rotationTo(currentLowerDir, targetLowerDir);
        QMatrix4x4 worldLowerRotM;
        worldLowerRotM.rotate(worldLowerRot);

        QMatrix4x4 lowerParentRotInv = getParentGlobalRotation(lowerIdx).inverted();
        QMatrix4x4 localLowerRotM = lowerParentRotInv * worldLowerRotM * getParentGlobalRotation(lowerIdx);

        // Apply rotation but preserve the forearm's length/position offset
        m_skeleton.bones[lowerIdx].localTransform = localLowerRotM * m_skeleton.bones[lowerIdx].localTransform;
        m_skeleton.bones[lowerIdx].localTransform.setColumn(3, QVector4D(lowerOriginalTranslation, 1.0f));
    }
}

void Scene3D::updatePose(const PoseKeypoints& pose)
{
    // Reset ALL bones to rest pose first to avoid accumulation
    for (int i = 0; i < (int)m_skeleton.bones.size(); ++i)
        m_skeleton.bones[i].localTransform = m_restLocalTransforms[i];

    // Retarget each arm directly from detected keypoint directions
    retargetArm(pose.right,
        "mixamorig:RightArm",
        "mixamorig:RightForeArm");

    retargetArm(pose.left,
        "mixamorig:LeftArm",
        "mixamorig:LeftForeArm");

    // Recompute world-space bone positions
    m_skeleton.updateGlobalTransforms();

    // Re-skin the mesh
    applySkinning();
}

void Scene3D::buildMeshEntities()
{
    for (int mi = 0; mi < (int)m_skeleton.meshes.size(); ++mi)
    {
        const MeshData& mesh = m_skeleton.meshes[mi];
        if (mesh.vertices.empty() || mesh.indices.empty()) continue;

        bool hasNormals = (mesh.normals.size() == mesh.vertices.size());
        int  stride = hasNormals ? 6 : 3;
        int  vertCount = (int)mesh.vertices.size() / 3;

        QByteArray vertBytes;
        vertBytes.resize(vertCount * stride * (int)sizeof(float));
        float* vptr = reinterpret_cast<float*>(vertBytes.data());
        for (int i = 0; i < vertCount; ++i)
        {
            vptr[i * stride + 0] = mesh.vertices[i * 3 + 0];
            vptr[i * stride + 1] = mesh.vertices[i * 3 + 1];
            vptr[i * stride + 2] = mesh.vertices[i * 3 + 2];
            if (hasNormals)
            {
                vptr[i * stride + 3] = mesh.normals[i * 3 + 0];
                vptr[i * stride + 4] = mesh.normals[i * 3 + 1];
                vptr[i * stride + 5] = mesh.normals[i * 3 + 2];
            }
        }

        QByteArray idxBytes;
        idxBytes.resize((int)mesh.indices.size() * (int)sizeof(uint));
        memcpy(idxBytes.data(), mesh.indices.data(),
            mesh.indices.size() * sizeof(uint));

        auto* vertexBuffer = new Qt3DCore::QBuffer(this);
        vertexBuffer->setData(vertBytes);

        auto* indexBuffer = new Qt3DCore::QBuffer(this);
        indexBuffer->setData(idxBytes);

        auto* geometry = new Qt3DCore::QGeometry(this);

        auto* posAttr = new Qt3DCore::QAttribute(geometry);
        posAttr->setName(Qt3DCore::QAttribute::defaultPositionAttributeName());
        posAttr->setVertexBaseType(Qt3DCore::QAttribute::Float);
        posAttr->setVertexSize(3);
        posAttr->setByteOffset(0);
        posAttr->setByteStride(stride * (uint)sizeof(float));
        posAttr->setCount((uint)vertCount);
        posAttr->setBuffer(vertexBuffer);
        geometry->addAttribute(posAttr);

        if (hasNormals)
        {
            auto* normAttr = new Qt3DCore::QAttribute(geometry);
            normAttr->setName(Qt3DCore::QAttribute::defaultNormalAttributeName());
            normAttr->setVertexBaseType(Qt3DCore::QAttribute::Float);
            normAttr->setVertexSize(3);
            normAttr->setByteOffset(3 * (uint)sizeof(float));
            normAttr->setByteStride(stride * (uint)sizeof(float));
            normAttr->setCount((uint)vertCount);
            normAttr->setBuffer(vertexBuffer);
            geometry->addAttribute(normAttr);
        }

        auto* idxAttr = new Qt3DCore::QAttribute(geometry);
        idxAttr->setAttributeType(Qt3DCore::QAttribute::IndexAttribute);
        idxAttr->setVertexBaseType(Qt3DCore::QAttribute::UnsignedInt);
        idxAttr->setCount((uint)mesh.indices.size());
        idxAttr->setBuffer(indexBuffer);
        geometry->addAttribute(idxAttr);

        auto* renderer = new Qt3DRender::QGeometryRenderer(this);
        renderer->setGeometry(geometry);
        renderer->setPrimitiveType(Qt3DRender::QGeometryRenderer::Triangles);

        auto* material = new Qt3DExtras::QPhongMaterial(this);
        material->setDiffuse(QColor(190, 165, 145));
        material->setAmbient(QColor(25, 18, 14));
        material->setSpecular(QColor(40, 35, 30));
        material->setShininess(12.0f);

        auto* entity = new Qt3DCore::QEntity(this);
        entity->addComponent(renderer);
        entity->addComponent(material);

        MeshRuntime rt;
        rt.vertexBuffer = vertexBuffer;
        rt.vertCount = vertCount;
        rt.meshIndex = mi;
        rt.hasNormals = hasNormals;
        m_runtimes.append(rt);
    }
}

void Scene3D::applySkinning()
{
    for (const MeshRuntime& rt : m_runtimes)
    {
        const MeshData& mesh = m_skeleton.meshes[rt.meshIndex];
        int stride = rt.hasNormals ? 6 : 3;

        QByteArray bytes;
        bytes.resize(rt.vertCount * stride * (int)sizeof(float));
        float* ptr = reinterpret_cast<float*>(bytes.data());

        for (int i = 0; i < rt.vertCount; ++i)
        {
            QVector4D restPos(
                mesh.vertices[i * 3 + 0],
                mesh.vertices[i * 3 + 1],
                mesh.vertices[i * 3 + 2],
                1.0f);

            QVector4D skinnedPos(0, 0, 0, 0);
            float totalWeight = 0.0f;

            for (const VertexWeight& vw : mesh.boneWeights[i])
            {
                if (vw.boneIndex < 0 ||
                    vw.boneIndex >= (int)m_skeleton.bones.size())
                    continue;

                const QMatrix4x4& G = m_skeleton.bones[vw.boneIndex].globalTransform;
                const QMatrix4x4& O = mesh.offsetMatrices[vw.boneIndex];
                skinnedPos += vw.weight * (G * O * restPos);
                totalWeight += vw.weight;
            }

            if (totalWeight < 1e-4f)
                skinnedPos = restPos;

            ptr[i * stride + 0] = skinnedPos.x();
            ptr[i * stride + 1] = skinnedPos.y();
            ptr[i * stride + 2] = skinnedPos.z();

            if (rt.hasNormals)
            {
                ptr[i * stride + 3] = mesh.normals[i * 3 + 0];
                ptr[i * stride + 4] = mesh.normals[i * 3 + 1];
                ptr[i * stride + 5] = mesh.normals[i * 3 + 2];
            }
        }

        rt.vertexBuffer->setData(bytes);
    }
}
