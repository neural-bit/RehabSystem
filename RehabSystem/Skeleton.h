#pragma once

#include <QString>
#include <QMatrix4x4>
#include <QVector3D>
#include <vector>

// One vertex-to-bone binding
struct VertexWeight
{
    int   boneIndex = -1;
    float weight = 0.0f;
};

// Raw mesh data loaded from the FBX
struct MeshData
{
    QString name;

    std::vector<float> vertices;   // x,y,z triples  (rest pose)
    std::vector<float> normals;    // x,y,z triples  (rest pose)
    std::vector<uint>  indices;    // triangle list
    std::vector<std::vector<VertexWeight>> boneWeights;
    std::vector<QMatrix4x4> offsetMatrices;
};

// One joint in the skeleton hierarchy
struct Bone
{
    QString    name;
    int        parentIndex = -1;
    QMatrix4x4 localTransform;
    QMatrix4x4 globalTransform;
    QVector3D  position;           // world-space tip, derived from globalTransform
};

// The full skeleton + mesh collection
class Skeleton
{
public:
    std::vector<Bone>     bones;
    std::vector<MeshData> meshes;

    // Returns index of bone with given name, or -1
    int findBone(const QString& name) const;

    // Recomputes globalTransform and position for every bone
    void updateGlobalTransforms();
};
