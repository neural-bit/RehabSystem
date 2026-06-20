#pragma once

#include "Skeleton.h"
#include <string>

class AssimpLoader
{
public:
    // Loads skeleton hierarchy AND mesh geometry (with skin weights) from an FBX.
    // Returns false if the file cannot be opened.
    static bool loadModel(const std::string& path, Skeleton& skeleton);
};
