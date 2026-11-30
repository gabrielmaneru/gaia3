#pragma once

#include <math/vector.h>

#include <cfloat>

// Note: Starts empty, inside out, so the first point sets both vertices
struct AABB
{
	Vec3 min = Vec3( Scalar( FLT_MAX ) );
	Vec3 max = Vec3( Scalar( -FLT_MAX ) );

	bool IsEmpty() const { return min.x > max.x || min.y > max.y || min.z > max.z; }

	void Add( const Vec3& point );
	void Add( const AABB& box );

	// Note: Zero for an empty box
	Vec3 GetCenter() const;
	Vec3 GetSize() const;

	// Note: Half the diagonal
	float GetRadius() const;
};
