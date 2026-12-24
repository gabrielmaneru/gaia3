#pragma once

// How hard a limit is held. By default it is fully hard, and a spring gives in a bit
struct ConstraintSpring
{
	ConstraintSpring() = default;

	// Note: distance is how far it is from its rest place, and frequency is in radians per second. With a damping of 1 or more it doesn't swing
	ConstraintSpring( float distance, float frequency, float damping, float stepTime );

	// Note: The speed at which the two bodies should separate
	float speed = 0.0f;

	// Note: The part of the needed impulse that it applies, and the part of the impulse so far that it gives back
	float stiffness = 1.0f;
	float give      = 0.0f;
};
