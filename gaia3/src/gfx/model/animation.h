#pragma once

#include <core/types.h>
#include <gfx/model/skeleton.h>
#include <math/matrixTransforms.h>
#include <math/vector.h>

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

struct AnimationClip
{
	// Note: Fine enough to land on a whole frame at any common frame rate
	static constexpr i64 kTicksPerSecond = 46186158000;

	// A key of a curve, its time in ticks
	struct Key
	{
		// Constant holds the value until the next key, or jumps to it with kConstantNext. Cubic follows the slopes:
		// kTangentUser ones stored in data, data[0] leaving this key and data[1] arriving at the next, in value per
		// second, or else ones worked out from the keys around (kTangentAuto, the same bit as kConstantNext).
		// kTangentClamp keeps a peak or a dip flat, kTangentBreak lets a key's two slopes differ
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

		// Note: Holds the first and last keys' values outside them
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

	enum class Target : u8
	{
		Position,
		Rotation,
		Scale
	};

	struct Channel
	{
		static constexpr u32 kNoBone = ~0u;

		u32    bone   = kNoBone;
		Target target = Target::Position;

		// Note: Only for a rotation, its curves are Euler angles in degrees turned in this order
		EulerOrder rotationOrder = EulerOrder::XYZ;

		// Note: The value where an axis has no curve
		Vec3                                defaultValue = Vec3::V_Zero;
		std::array<std::optional<Curve>, 3> curves;

		Vec3 Sample( i64 time ) const;
	};

	struct Layer
	{
		std::string          name;
		std::vector<Channel> channels;
	};

	std::string        name;
	i64                start = 0;
	i64                stop  = 0;
	std::vector<Layer> layers;

	double GetLength() const { return static_cast<double>( stop - start ) / static_cast<double>( kTicksPerSecond ); }

	i64 GetTime( double seconds ) const { return start + static_cast<i64>( seconds * static_cast<double>( kTicksPerSecond ) ); }
};

// A model's clips, one per model resource, which pose the Skeleton of each instance
struct AnimationLibrary
{
	std::vector<AnimationClip> clips;

	// Note: The frames keys land on
	double frameRate = 30.0;

	bool IsEmpty() const { return clips.empty(); }

	const AnimationClip* FindClip( std::string_view name ) const;

	// Note: Every bone at its default, then the clip's bones at seconds, layers replacing rather than blending. Pose afterwards
	void Sample( const AnimationClip* clip, double seconds, const SkeletonData& skeletonData, Skeleton& skeleton ) const;
};
