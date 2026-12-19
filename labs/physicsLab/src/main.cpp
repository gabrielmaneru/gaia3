#include "labEditor.h"
#include "scenes/contactPairScene.h"
#include "scenes/contactWorldScene.h"
#include "scenes/gjkScene.h"
#include "scenes/jointScene.h"
#include "scenes/meshContactScene.h"
#include "scenes/queryScene.h"
#include "scenes/satScene.h"
#include "scenes/solverScene.h"

int main( int argc, char** argv )
{
	const std::vector<LabSceneMakerFn> sceneMakerFns = {
	    []() { return new_unique<ContactPairScene>(); },
	    []() { return new_unique<SatScene>(); },
	    []() { return new_unique<GjkScene>(); },
	    []() { return new_unique<MeshContactScene>(); },
	    []() { return new_unique<ContactWorldScene>(); },
	    []() { return new_unique<SolverScene>(); },
	    []() { return new_unique<JointScene>(); },
	    []() { return new_unique<QueryScene>(); },
	};
	return RunLab( "Physics Lab", sceneMakerFns, argc, argv );
}
