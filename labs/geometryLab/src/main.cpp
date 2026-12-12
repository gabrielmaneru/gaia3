#include "labEditor.h"
#include "scenes/boundingVolumeScene.h"
#include "scenes/bvhScene.h"
#include "scenes/closestPointScene.h"
#include "scenes/cullingScene.h"
#include "scenes/overlapScene.h"
#include "scenes/raycastScene.h"
#include "scenes/shapesScene.h"

int main( int argc, char** argv )
{
	const std::vector<LabSceneMakerFn> sceneMakerFns = {
	    []() { return new_unique<ShapesScene>(); },
	    []() { return new_unique<ClosestPointScene>(); },
	    []() { return new_unique<OverlapScene>(); },
	    []() { return new_unique<RaycastScene>(); },
	    []() { return new_unique<BoundingVolumeScene>(); },
	    []() { return new_unique<BvhScene>(); },
	    []() { return new_unique<CullingScene>(); },
	};
	return RunLab( "Geometry Lab", sceneMakerFns, argc, argv );
}
