#pragma once

#include <core/math/quaternion.h>
#include <core/math/vector.h>

struct RigidTransform;

// A position, a rotation and a scale, like an entity's or a bone's
struct ScaledTransform
{
	ScaledTransform() = default;

	constexpr explicit ScaledTransform( Vec3 _pos, Quat _rot, Vec3 _scl )
	    : position( _pos ), rotation( _rot ), scale( _scl ) {}

	explicit ScaledTransform( const RigidTransform& transform, const Vec3& _scl = Vec3::V_One );

	ScaledTransform  operator*( const ScaledTransform& rhs ) const;
	ScaledTransform& operator*=( const ScaledTransform& rhs );

	static const ScaledTransform V_Identity;

	Vec3 position = Vec3::V_Zero;
	Quat rotation = Quat::V_Identity;
	Vec3 scale    = Vec3::V_One;

	// Note: False when the scale of any axis is 0
	bool IsInvertible() const;

	// Note: Compares exactly
	bool IsIdentity() const;
};

inline constexpr ScaledTransform ScaledTransform::V_Identity = ScaledTransform();
