#pragma once

#include <core/math/shapes/segment.h>

// A cylinder around a segment, with a flat cap at each end
struct Cylinder
{
	Cylinder() = default;

	explicit Cylinder( const Segment& _segment, float _radius )
	    : segment( _segment ), radius( _radius )
	{
	}

	Segment segment;
	float   radius = 0.0f;

	Cylinder Transformed( const RigidTransform& transform ) const { return Cylinder( segment.Transformed( transform ), radius ); }
};
