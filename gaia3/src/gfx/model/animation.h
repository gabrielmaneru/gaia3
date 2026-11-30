#pragma once

#include <core/types.h>
#include <gfx/model/skeleton.h>
#include <math/matrix.h>
#include <math/transform.h>
#include <math/vector.h>

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// An FBX animation stack, like "fly", playing from start to stop. Its layers' channels each move one part of a node,
// translation, rotation or scaling, through up to three curves of keys
struct AnimationClip
{
	static constexpr i64 kTicksPerSecond = 46186158000;

	// A key of a curve, its time in ticks
	struct Key
	{
		// FBX's key flags. Constant holds the value until the next key, or jumps to it with kConstantNext. Cubic
		// follows the slopes: kTangentUser ones stored in data, data[0] leaving this key and data[1] arriving at the
		// next, in value per second, or else ones worked out from the keys around (kTangentAuto, the same bit as
		// kConstantNext). kTangentClamp keeps a peak or a dip flat, kTangentBreak lets a key's two slopes differ
		static constexpr i32 kConstant      = 0x02;
		static constexpr i32 kLinear        = 0x04;
		static constexpr i32 kCubic         = 0x08;
		static constexpr i32 kInterpolation = kConstant | kLinear | kCubic;
		static constexpr i32 kConstantNext  = 0x100;
		static constexpr i32 kTangentAuto   = 0x100;
		static constexpr i32 kTangentTCB    = 0x200;
		static constexpr i32 kTangentUser   = 0x400;
		static constexpr i32 kTangentBreak  = 0x800;
		static constexpr i32 kTangentClamp  = 0x1000 | 0x4000;

		i64                  time  = 0;
		float                value = 0.0f;
		i32                  flags = 0;
		std::array<float, 4> data  = {};

		bool operator==( const Key& rhs ) const = default;
	};

	struct Curve
	{
		float            defaultValue = 0.0f;
		std::vector<Key> keys;
		i64              sourceId = 0;

		// Note: Holds the first and last keys' values outside them, weighted tangents are read as plain ones
		float Sample( i64 time ) const;

		// Note: In value per second
		double GetArrivingSlope( u64 index ) const;
		double GetLeavingSlope( u64 index ) const;

		// Note: The arriving slope is stored on the key before, so the curve only changes around this key
		void SetSlopes( u64 index, double arriving, double leaving );

		void SetAutoSlopes( u64 index );

		i32  GetInterpolation( u64 index ) const;
		void SetInterpolation( u64 index, i32 interpolation );

		// Note: Kept between the keys either side
		bool MoveKey( u64 index, i64 time, float value );

		// Note: Keeps the curve's shape, returns the key already there when there is one
		u64 InsertKey( i64 time );
	};

	struct Channel
	{
		static constexpr u32 kNoNode = ~0u;

		u32         node = kNoNode;
		std::string property;

		// Note: The value where a part has no curve
		Vec3                                defaultValue = Vec3::V_Zero;
		std::array<std::optional<Curve>, 3> curves;
		i64                                 sourceId = 0;

		Vec3 Sample( i64 time ) const;
	};

	struct Layer
	{
		std::string          name;
		std::vector<Channel> channels;
		i64                  sourceId = 0;
	};

	std::string        name;
	i64                start = 0;
	i64                stop  = 0;
	std::vector<Layer> layers;
	i64                sourceId = 0;

	double GetLength() const { return static_cast<double>( stop - start ) / static_cast<double>( kTicksPerSecond ); }

	i64 GetTime( double seconds ) const { return start + static_cast<i64>( seconds * static_cast<double>( kTicksPerSecond ) ); }
};

// A node's place in its parent in the parts FBX keeps it in, which its curves change one at a time. Angles in
// degrees, rotationOrder 0 is XYZ turning around X first, then XZY, YZX, YXZ, ZXY and ZYX
struct TransformParts
{
	Vec3 translation   = Vec3::V_Zero;
	Vec3 rotation      = Vec3::V_Zero;
	Vec3 scaling       = Vec3::V_One;
	int  rotationOrder = 0;

	Vec3 preRotation    = Vec3::V_Zero;
	Vec3 postRotation   = Vec3::V_Zero;
	Vec3 rotationOffset = Vec3::V_Zero;
	Vec3 rotationPivot  = Vec3::V_Zero;
	Vec3 scalingOffset  = Vec3::V_Zero;
	Vec3 scalingPivot   = Vec3::V_Zero;

	// Note: T * Roff * Rp * Rpre * R * Rpost^-1 * Rp^-1 * Soff * Sp * S * Sp^-1, pre and post rotations always XYZ
	Matrix44 ToMatrix44() const;

	// Note: Keeps the pivots, offsets, pre and post rotations and rotation order
	void SetFromTransform( const Transform& transform );

	// Note: The part an FBX property like "Lcl Rotation" names, others are ignored
	void SetPart( std::string_view property, const Vec3& value );

	// Note: Where the middle turn is a quarter, the first angle is 0 and the last takes the whole turn
	static Vec3 GetEulerDegrees( const Matrix44& rotation, int order );

	// Note: The spheric order is read as XYZ
	static Matrix44 MakeEulerRotation( const Vec3& degrees, int order );
};

// A model's clips, one per model resource, which pose the Skeleton of each instance. A channel's node is the bone
// with the same index, and its curves change that bone's FBX parts
struct AnimationLibrary
{
	std::vector<AnimationClip> clips;

	// Note: One per bone, made from its default transform where the file had none
	std::vector<TransformParts> boneParts;

	bool IsEmpty() const { return clips.empty(); }

	const AnimationClip* FindClip( std::string_view name ) const;

	// Note: Every bone at its default, then the clip's bones at seconds, layers replacing rather than blending. Pose afterwards
	void Sample( const AnimationClip* clip, double seconds, const SkeletonData& skeletonData, Skeleton& skeleton ) const;
};
