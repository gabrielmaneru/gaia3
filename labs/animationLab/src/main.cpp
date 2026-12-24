#include "labEditor.h"
#include "scenes/clipsScene.h"

int main( int argc, char** argv )
{
	const std::vector<LabSceneMakerFn> sceneMakerFns = {
	    []() { return new_unique<ClipsScene>(); },
	};
	return RunLab( "Animation Lab", sceneMakerFns, argc, argv );
}
