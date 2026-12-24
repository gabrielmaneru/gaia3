#pragma once

#include <core/math/conversions.h>
#include <core/math/matrix.h>
#include <core/math/scaledTransform.h>
#include <core/math/vector.h>

#include <string_view>

// A node's place in its parent, in the parts that FBX uses, which its curves change one by one. Only FbxFile uses it, as the engine has plain
// transforms. Angles are in degrees. EulerOrder has the same values as FBX's RotationOrder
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

	// Note: T * Roff * Rp * Rpre * R * Rpost^-1 * Rp^-1 * Soff * Sp * S * Sp^-1, where the pre and post rotations are always XYZ
	Matrix44 ToMatrix44() const;

	// Note: Sets the part that an FBX property names, like "Lcl Rotation". Any other is ignored
	void SetPart( std::string_view property, const Vec3& value );

	// Note: Whether translation, rotation and scale are all it has, so its curves can be kept as they are
	bool IsPlain() const;
};
