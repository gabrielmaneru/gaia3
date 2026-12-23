#pragma once

#include <core/math/matrix.h>
#include <core/math/shapes/segment.h>

struct RigidTransform;

// Note: Every point within radius of the segment, a sphere when its ends meet
struct Capsule
{
	Capsule() = default;

	explicit Capsule( const Segment& _segment, float _radius )
	    : segment( _segment ), radius( _radius )
	{
	}

	Segment segment;
	float   radius = 0.0f;

	// Note: The radius grows by the matrix's largest stretch, so it holds the transformed capsule
	Capsule Transformed( const Matrix44& matrix ) const;
	Capsule Transformed( const RigidTransform& transform ) const;
};
