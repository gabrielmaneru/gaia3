#pragma once

#include <core/math/quaternion.h>
#include <core/math/vector.h>

struct ScaledTransform;

// A position and a rotation without scale, like a body's
struct RigidTransform
{
	RigidTransform() = default;

	constexpr explicit RigidTransform( const Vec3& _pos, const Quat& _rot )
	    : position( _pos ), rotation( _rot ) {}

	// Note: Leaves out the scale
	explicit RigidTransform( const ScaledTransform& transform );

	RigidTransform  operator*( const RigidTransform& rhs ) const;
	RigidTransform& operator*=( const RigidTransform& rhs );

	// Note: Compares exactly
	bool operator==( const RigidTransform& rhs ) const = default;

	static const RigidTransform V_Identity;

	Vec3 position = Vec3::V_Zero;
	Quat rotation = Quat::V_Identity;
};

inline constexpr RigidTransform RigidTransform::V_Identity = RigidTransform();
