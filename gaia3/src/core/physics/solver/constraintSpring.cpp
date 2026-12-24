#include "constraintSpring.h"

ConstraintSpring::ConstraintSpring( float distance, float frequency, float damping, float stepTime )
{
	// Note: Uses where the spring will be at the end of the step, which keeps even stiff springs stable
	const float resistance = 2.0f * damping + stepTime * frequency;
	const float hold       = stepTime * frequency * resistance;

	speed     = distance * frequency / resistance;
	stiffness = hold / ( 1.0f + hold );
	give      = 1.0f / ( 1.0f + hold );
}
