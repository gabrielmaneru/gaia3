#pragma once

#include <math/conversions.h>
#include <math/matrix.h>
#include <math/scaledTransform.h>
#include <math/vector.h>

#include <string_view>

// A node's place in its parent in the parts FBX keeps it in, which FBX curves change one at a time. Only the FBX
// reader and writer use it, the engine keeps plain transforms. Angles in degrees, rotationOrder is FBX's
// RotationOrder, whose values EulerOrder shares
struct TransformParts
{
	Vec3       translation   = Vec3::V_Zero;
	Vec3       rotation      = Vec3::V_Zero;
	Vec3       scaling       = Vec3::V_One;
	EulerOrder rotationOrder = EulerOrder::XYZ;

	Vec3 preRotation    = Vec3::V_Zero;
	Vec3 postRotation   = Vec3::V_Zero;
	Vec3 rotationOffset = Vec3::V_Zero;
	Vec3 rotationPivot  = Vec3::V_Zero;
	Vec3 scalingOffset  = Vec3::V_Zero;
	Vec3 scalingPivot   = Vec3::V_Zero;

	// Note: T * Roff * Rp * Rpre * R * Rpost^-1 * Rp^-1 * Soff * Sp * S * Sp^-1, pre and post rotations always XYZ
	Matrix44 ToMatrix44() const;

	// Note: Keeps the pivots, offsets, pre and post rotations and rotation order
	void SetFromTransform( const ScaledTransform& transform );

	// Note: The part an FBX property like "Lcl Rotation" names, others are ignored
	void SetPart( std::string_view property, const Vec3& value );

	// Note: True when the curves can be kept as they are, translation, rotation and scaling then being the bone's own
	bool IsPlain() const;
};
