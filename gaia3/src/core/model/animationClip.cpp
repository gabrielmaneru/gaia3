#include "animationClip.h"

#include <algorithm>

namespace
{
// Note: In value per tick. It is flat at both ends of the curve and, when clamped, on a peak or a dip
double GetAutoSlope( const std::vector<AnimationClip::Key>& keys, u64 index )
{
	if( index == 0 || index + 1 >= keys.size() )
		return 0.0;

	const AnimationClip::Key& previous = keys[index - 1];
	const AnimationClip::Key& key      = keys[index];
	const AnimationClip::Key& next     = keys[index + 1];
	if( ( key.flags & AnimationClip::Key::kTangentClamp ) != 0 && ( key.value - previous.value ) * ( next.value - key.value ) <= 0.0f )
		return 0.0;

	return static_cast<double>( next.value - previous.value ) / static_cast<double>( next.time - previous.time );
}
} // namespace

float AnimationClip::Curve::Sample( i64 time ) const
{
	if( keys.empty() )
		return defaultValue;
	if( time <= keys.front().time )
		return keys.front().value;
	if( time >= keys.back().time )
		return keys.back().value;

	const auto nextIt = std::upper_bound( keys.begin(), keys.end(), time, []( i64 value, const AnimationClip::Key& key ) { return value < key.time; } );
	const u64  index  = static_cast<u64>( nextIt - keys.begin() ) - 1;

	const AnimationClip::Key& key  = keys[index];
	const AnimationClip::Key& next = keys[index + 1];
	const double              span = static_cast<double>( next.time - key.time );
	const double              s    = static_cast<double>( time - key.time ) / span;

	if( ( key.flags & AnimationClip::Key::kConstant ) != 0 )
		return ( key.flags & AnimationClip::Key::kConstantNext ) != 0 ? next.value : key.value;

	if( ( key.flags & AnimationClip::Key::kCubic ) == 0 )
		return static_cast<float>( key.value + ( next.value - key.value ) * s );

	double leaving  = 0.0;
	double arriving = 0.0;
	if( ( key.flags & AnimationClip::Key::kTangentUser ) != 0 )
	{
		leaving  = key.data[0] / static_cast<double>( AnimationClip::kTicksPerSecond );
		arriving = key.data[1] / static_cast<double>( AnimationClip::kTicksPerSecond );
	}
	else
	{
		leaving  = GetAutoSlope( keys, index );
		arriving = GetAutoSlope( keys, index + 1 );
	}

	// Note: A Hermite curve between both keys, with those slopes
	const double s2 = s * s;
	const double s3 = s2 * s;
	return static_cast<float>( ( 2.0 * s3 - 3.0 * s2 + 1.0 ) * key.value + ( s3 - 2.0 * s2 + s ) * span * leaving + ( -2.0 * s3 + 3.0 * s2 ) * next.value + ( s3 - s2 ) * span * arriving );
}

double AnimationClip::Curve::GetArrivingSlope( u64 index ) const
{
	if( index >= keys.size() )
		return 0.0;

	if( index > 0 && ( keys[index - 1].flags & AnimationClip::Key::kTangentUser ) != 0 )
		return keys[index - 1].data[1];

	return GetAutoSlope( keys, index ) * static_cast<double>( AnimationClip::kTicksPerSecond );
}

double AnimationClip::Curve::GetLeavingSlope( u64 index ) const
{
	if( index >= keys.size() )
		return 0.0;

	if( ( keys[index].flags & AnimationClip::Key::kTangentUser ) != 0 )
		return keys[index].data[0];

	return GetAutoSlope( keys, index ) * static_cast<double>( AnimationClip::kTicksPerSecond );
}

Vec3 AnimationClip::Channel::Sample( i64 time ) const
{
	const float defaults[3] = { defaultValue.x, defaultValue.y, defaultValue.z };
	float       values[3]   = {};
	for( int i = 0; i < 3; ++i )
	{
		values[i] = curves[i].has_value() ? curves[i]->Sample( time ) : defaults[i];
	}
	return Vec3( values[0], values[1], values[2] );
}

const AnimationClip::Mark* AnimationClip::FindMark( std::string_view markName ) const
{
	for( const Mark& mark : marks )
	{
		if( mark.name == markName )
			return &mark;
	}
	return nullptr;
}

const AnimationClip* AnimationLibrary::FindClip( std::string_view name ) const
{
	for( const AnimationClip& clip : clips )
	{
		if( clip.name == name )
			return &clip;
	}
	return nullptr;
}
