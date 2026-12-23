#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>

struct RigidTransform;

#include <cfloat>

// Note: Axis aligned. Starts empty, inside out, so the first point sets both corners
struct BoundingBox
{
	Vec3 min = Vec3( Scalar( FLT_MAX ) );
	Vec3 max = Vec3( Scalar( -FLT_MAX ) );

	bool IsEmpty() const { return min.x > max.x || min.y > max.y || min.z > max.z; }

	void Add( const Vec3& point );
	void Add( const BoundingBox& box );

	// Note: The faces count as inside
	bool Contains( const Vec3& point ) const;

	// Note: Zero for an empty box
	Vec3 GetCenter() const;
	Vec3 GetSize() const;

	// Note: Half the diagonal
	float GetRadius() const;

	// Note: With margin more on every side
	BoundingBox Grown( float margin ) const;

	// Note: The box around its eight corners once transformed, empty stays empty
	BoundingBox Transformed( const Matrix44& matrix ) const;
	BoundingBox Transformed( const RigidTransform& transform ) const;
};

// Note: The same in two dimensions, like a rectangle on screen
struct BoundingBox2D
{
	Vec2 min = Vec2( FLT_MAX, FLT_MAX );
	Vec2 max = Vec2( -FLT_MAX, -FLT_MAX );

	bool IsEmpty() const { return min.x > max.x || min.y > max.y; }

	void Add( const Vec2& point );
	void Add( const BoundingBox2D& box );

	// Note: The edges count as inside
	bool Contains( const Vec2& point ) const;

	// Note: Zero for an empty box
	Vec2 GetCenter() const;
	Vec2 GetSize() const;
};
