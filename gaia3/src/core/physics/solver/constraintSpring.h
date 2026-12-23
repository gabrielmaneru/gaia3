#pragma once

// How hard a limit is held. By default fully and right away, and as a spring it gives in a bit
struct ConstraintSpring
{
	ConstraintSpring() = default;

	// Note: distance is how far it is from where it rests, frequency in radians per second. A damping of 1 or more never
	// swings past it
	ConstraintSpring( float distance, float frequency, float damping, float stepTime );

	// Note: How fast two bodies should part
	float speed = 0.0f;

	// Note: The share of the impulse that would reach that speed, and of the one already pushed with that it lets go
	float stiffness = 1.0f;
	float give      = 0.0f;
};
