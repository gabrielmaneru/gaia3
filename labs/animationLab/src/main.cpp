#include "labEditor.h"
#include "scenes/clipsScene.h"
#include "scenes/crossfadeScene.h"
#include "scenes/layersScene.h"
#include "scenes/locomotionScene.h"
#include "scenes/stateMachineScene.h"

int main( int argc, char** argv )
{
	const std::vector<LabSceneMakerFn> sceneMakerFns = {
	    []() { return new_unique<ClipsScene>(); },
	    []() { return new_unique<CrossfadeScene>(); },
	    []() { return new_unique<LocomotionScene>(); },
	    []() { return new_unique<LayersScene>(); },
	    []() { return new_unique<StateMachineScene>(); },
	};
	return RunLab( "Animation Lab", sceneMakerFns, argc, argv );
}
