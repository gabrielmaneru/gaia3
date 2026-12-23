#pragma once

#include <core/math/quaternion.h>
#include <core/math/vector.h>

struct ScaledTransform;

// A place and a rotation without a scale, like a body's, which moves and turns but never stretches
struct RigidTransform
{
	RigidTransform() = default;

	constexpr explicit RigidTransform( const Vec3& _pos, const Quat& _rot )
	    : position( _pos ), rotation( _rot ) {}

	// Note: Drops the scale
	explicit RigidTransform( const ScaledTransform& transform );

	RigidTransform  operator*( const RigidTransform& rhs ) const;
	RigidTransform& operator*=( const RigidTransform& rhs );

	// Note: Exactly
	bool operator==( const RigidTransform& rhs ) const = default;

	static const RigidTransform V_Identity;

	Vec3 position = Vec3::V_Zero;
	Quat rotation = Quat::V_Identity;
};

inline constexpr RigidTransform RigidTransform::V_Identity = RigidTransform();
