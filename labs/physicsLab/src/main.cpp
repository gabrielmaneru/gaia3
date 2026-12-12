#include "labEditor.h"
#include "scenes/contactPairScene.h"
#include "scenes/contactWorldScene.h"
#include "scenes/meshContactScene.h"
#include "scenes/satScene.h"

int main( int argc, char** argv )
{
	const std::vector<LabSceneMakerFn> sceneMakerFns = {
	    []() { return new_unique<ContactPairScene>(); },
	    []() { return new_unique<SatScene>(); },
	    []() { return new_unique<MeshContactScene>(); },
	    []() { return new_unique<ContactWorldScene>(); },
	};
	return RunLab( "Physics Lab", sceneMakerFns, argc, argv );
}
