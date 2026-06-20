#include "Skeleton.h"

int Skeleton::findBone(const QString& name) const
{
    for (int i = 0; i < (int)bones.size(); ++i)
        if (bones[i].name == name)
            return i;
    return -1;
}

void Skeleton::updateGlobalTransforms()
{
    for (int i = 0; i < (int)bones.size(); ++i)
    {
        if (bones[i].parentIndex < 0)
            bones[i].globalTransform = bones[i].localTransform;
        else
            bones[i].globalTransform =
            bones[bones[i].parentIndex].globalTransform *
            bones[i].localTransform;

        // Position = translation column of the global matrix
        bones[i].position = bones[i].globalTransform.column(3).toVector3D();
    }
}
