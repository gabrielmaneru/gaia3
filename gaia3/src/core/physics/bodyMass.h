#pragma once

#include <core/math/quaternion.h>
#include <core/math/vector.h>
#include <core/system/types.h>

enum class BodyType : u8
{
	Static,    // Never moves
	Kinematic, // Moves at its velocity, and nothing pushes it
	Dynamic    // Moved by gravity, forces and impulses
};

// How hard a body is to push and to turn
struct BodyMass
{
	BodyType type = BodyType::Dynamic;
	float    mass = 1.0f;

	// Note: In the body's space. The inertia is for its whole mass, around those axes
	Vec3 centroid = Vec3::V_Zero;
	Vec3 inertia  = Vec3::V_One;
	Quat inertiaAxes;

	// Note: Around these axes of the world nothing turns it while it is Dynamic
	bool bLockedX = false;
	bool bLockedY = false;
	bool bLockedZ = false;

	bool HasLockedRotation() const { return bLockedX || bLockedY || bLockedZ; }
	Vec3 RemoveLocked( const Vec3& vector ) const;

	// Note: 0 unless Dynamic, as if the others had endless mass. The same around a locked axis, that
	// ApplyInertia doesn't look at. The axes are those of the inertia as
	// the body is turned
	float GetInverseMass() const;
	Vec3  ApplyInertia( const Quat& axes, const Vec3& angularVelocity ) const;
	Vec3  ApplyInverseInertia( const Quat& axes, const Vec3& angularMomentum ) const;

private:
	Vec3 ApplyLockedInverseInertia( const Quat& axes, const Vec3& angularMomentum ) const;
};
