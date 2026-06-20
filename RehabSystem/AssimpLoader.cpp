#include "AssimpLoader.h"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

#include <QDebug>


// Assimp stores matrices in row-major order; QMatrix4x4 constructor expects
// values in row-major order too, but the Assimp naming convention is:
//   a1..a4 = first ROW,  b1..b4 = second ROW, etc.
// So the correct mapping is:
static QMatrix4x4 toQt(const aiMatrix4x4& m)
{
    return QMatrix4x4(
        m.a1, m.a2, m.a3, m.a4,
        m.b1, m.b2, m.b3, m.b4,
        m.c1, m.c2, m.c3, m.c4,
        m.d1, m.d2, m.d3, m.d4);
}


// Walk the node tree and build the bone list (depth-first, parent before child)
static void processNode(aiNode* node, int parentIndex, Skeleton& skeleton)
{
    Bone bone;
    bone.name = QString::fromUtf8(node->mName.C_Str());
    bone.parentIndex = parentIndex;
    bone.localTransform = toQt(node->mTransformation);

    int myIndex = static_cast<int>(skeleton.bones.size());
    skeleton.bones.push_back(bone);

    for (unsigned int i = 0; i < node->mNumChildren; ++i)
        processNode(node->mChildren[i], myIndex, skeleton);
}

// Extract mesh geometry + skin weights from every mesh in the scene
static void extractMeshes(const aiScene* scene, Skeleton& skeleton)
{
    for (unsigned int m = 0; m < scene->mNumMeshes; ++m)
    {
        aiMesh* aiM = scene->mMeshes[m];
        MeshData mesh;
        mesh.name = QString::fromUtf8(aiM->mName.C_Str());

        // vertices + normals (rest pose)
        for (unsigned int v = 0; v < aiM->mNumVertices; ++v)
        {
            mesh.vertices.push_back(aiM->mVertices[v].x);
            mesh.vertices.push_back(aiM->mVertices[v].y);
            mesh.vertices.push_back(aiM->mVertices[v].z);

            if (aiM->HasNormals())
            {
                mesh.normals.push_back(aiM->mNormals[v].x);
                mesh.normals.push_back(aiM->mNormals[v].y);
                mesh.normals.push_back(aiM->mNormals[v].z);
            }
        }

        // triangle indices
        for (unsigned int f = 0; f < aiM->mNumFaces; ++f)
        {
            const aiFace& face = aiM->mFaces[f];
            for (unsigned int i = 0; i < face.mNumIndices; ++i)
                mesh.indices.push_back(face.mIndices[i]);
        }

        // bone weights + offset matrices
        int numVerts = static_cast<int>(aiM->mNumVertices);
        mesh.boneWeights.resize(numVerts);
        mesh.offsetMatrices.resize(skeleton.bones.size()); // identity by default

        for (unsigned int b = 0; b < aiM->mNumBones; ++b)
        {
            aiBone* aiBone = aiM->mBones[b];
            QString boneName = QString::fromUtf8(aiBone->mName.C_Str());
            int boneIdx = skeleton.findBone(boneName);

            if (boneIdx < 0)
            {
                continue;
            }

            // Inverse bind-pose (offset) matrix
            mesh.offsetMatrices[boneIdx] = toQt(aiBone->mOffsetMatrix);

            for (unsigned int w = 0; w < aiBone->mNumWeights; ++w)
            {
                unsigned int vertIdx = aiBone->mWeights[w].mVertexId;
                float        weight = aiBone->mWeights[w].mWeight;
                if (weight > 0.0001f)
                    mesh.boneWeights[vertIdx].push_back({ boneIdx, weight });
            }
        }

        skeleton.meshes.push_back(std::move(mesh));
    }
}

bool AssimpLoader::loadModel(const std::string& path, Skeleton& skeleton)
{
    Assimp::Importer importer;

    const aiScene* scene = importer.ReadFile(
        path,
        aiProcess_Triangulate |
        aiProcess_GenSmoothNormals |
        aiProcess_LimitBoneWeights |
        aiProcess_JoinIdenticalVertices);

    if (!scene || !scene->mRootNode)
    {
        return false;
    }

    processNode(scene->mRootNode, -1, skeleton);
    skeleton.updateGlobalTransforms();

    extractMeshes(scene, skeleton);

    return true;
}
