#include "dofData.h"

#include <core/model/skeletonData.h>

DofData::DofData( const SkeletonData& skeletonData )
    : defaults( skeletonData.GetRestPose().bones )
{
}
