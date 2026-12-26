#pragma once

#include <core/math/conversions.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

struct AnimationClip
{
	// Note: Small enough that whole frames of any common frame rate fall on a tick
	static constexpr i64 kTicksPerSecond = 46186158000;

	// A key of a curve. Its time is in ticks
	struct Key
	{
		// Constant keeps the value until the next key, or jumps to the next value with kConstantNext. Cubic follows slopes. With kTangentUser they
		// are in data, where data[0] leaves this key and data[1] arrives at the next, in value per second. With kTangentAuto, which is the same
		// bit as kConstantNext, they come from the keys around. kTangentClamp keeps a peak or a dip flat, and kTangentBreak lets the two slopes of
		// a key differ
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

		// Note: Before the first key and after the last, it keeps their value
		float Sample( i64 time ) const;

		// Note: Both in value per second
		double GetArrivingSlope( u64 index ) const;
		double GetLeavingSlope( u64 index ) const;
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

		// Note: Only for a rotation. Its curves are Euler angles in degrees, applied in this order
		EulerOrder rotationOrder = EulerOrder::XYZ;

		// Note: The value of an axis without a curve
		Vec3                                defaultValue = Vec3::V_Zero;
		std::array<std::optional<Curve>, 3> curves;

		Vec3 Sample( i64 time ) const;
	};

	struct Layer
	{
		std::string          name;
		std::vector<Channel> channels;
	};

	// A moment of the clip with a name, like the ones where the feet pass each other. Its time is in ticks, like a key
	struct Mark
	{
		std::string name;
		i64         time = 0;

		bool operator==( const Mark& rhs ) const = default;
	};

	std::string        name;
	i64                start = 0;
	i64                stop  = 0;
	std::vector<Layer> layers;

	// Note: Several can have the same name, like one for each foot
	std::vector<Mark> marks;

	// Note: In m/s, how fast the entity has to go for its feet to stay in place. 0 for a clip that isn't for moving
	float groundSpeed = 0.0f;

	double GetLength() const { return static_cast<double>( stop - start ) / static_cast<double>( kTicksPerSecond ); }

	i64 GetTime( double seconds ) const { return start + static_cast<i64>( seconds * static_cast<double>( kTicksPerSecond ) ); }

	// Note: The first one with that name, or null
	const Mark* FindMark( std::string_view markName ) const;
};

// The clips of a .clips, or of a model that is being edited
struct AnimationLibrary
{
	std::vector<AnimationClip> clips;

	// Note: The frame rate that keys are placed at
	double frameRate = 30.0;

	bool IsEmpty() const { return clips.empty(); }

	const AnimationClip* FindClip( std::string_view name ) const;
};
