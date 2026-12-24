#include "labEditor.h"
#include "scenes/clipsScene.h"
#include "scenes/crossfadeScene.h"

int main( int argc, char** argv )
{
	const std::vector<LabSceneMakerFn> sceneMakerFns = {
	    []() { return new_unique<ClipsScene>(); },
	    []() { return new_unique<CrossfadeScene>(); },
	};
	return RunLab( "Animation Lab", sceneMakerFns, argc, argv );
}
