#include "animation.h"

#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>

#include <algorithm>
#include <cmath>

namespace
{
// Note: A constant key keeps the bit kTangentAuto shares with kConstantNext
void SetUserTangent( AnimationClip::Key& key )
{
	const i32 modes = ( key.flags & AnimationClip::Key::kConstant ) != 0 ? AnimationClip::Key::kTangentTCB : AnimationClip::Key::kTangentAuto | AnimationClip::Key::kTangentTCB;
	key.flags       = ( key.flags & ~modes ) | AnimationClip::Key::kTangentUser;
}

// Note: In value per tick, flat at the ends and, when clamped, on a peak or a dip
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

	// Note: A Hermite curve from key to next with those slopes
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

void AnimationClip::Curve::SetSlopes( u64 index, double arriving, double leaving )
{
	if( index >= keys.size() )
		return;

	// Note: Read before anything changes
	const double previousLeaving = index > 0 ? GetLeavingSlope( index - 1 ) : 0.0;
	const double nextArriving    = index + 1 < keys.size() ? GetArrivingSlope( index + 1 ) : 0.0;
	if( index > 0 )
	{
		AnimationClip::Key& previous = keys[index - 1];
		SetUserTangent( previous );
		previous.data[0] = static_cast<float>( previousLeaving );
		previous.data[1] = static_cast<float>( arriving );
	}

	AnimationClip::Key& key = keys[index];
	SetUserTangent( key );
	key.data[0] = static_cast<float>( leaving );
	key.data[1] = static_cast<float>( nextArriving );
}

void AnimationClip::Curve::SetAutoSlopes( u64 index )
{
	if( index >= keys.size() )
		return;

	AnimationClip::Key& key = keys[index];
	key.flags               = key.flags & ~( AnimationClip::Key::kTangentTCB | AnimationClip::Key::kTangentUser | AnimationClip::Key::kTangentBreak );
	if( ( key.flags & AnimationClip::Key::kConstant ) == 0 )
	{
		key.flags |= AnimationClip::Key::kTangentAuto;
	}
	if( index > 0 && ( keys[index - 1].flags & AnimationClip::Key::kTangentUser ) != 0 )
	{
		keys[index - 1].data[1] = static_cast<float>( GetAutoSlope( keys, index ) * static_cast<double>( AnimationClip::kTicksPerSecond ) );
	}
}

i32 AnimationClip::Curve::GetInterpolation( u64 index ) const
{
	if( index >= keys.size() )
		return AnimationClip::Key::kCubic;

	const i32 flags = keys[index].flags;
	return ( flags & AnimationClip::Key::kConstant ) != 0 ? AnimationClip::Key::kConstant : ( ( flags & AnimationClip::Key::kCubic ) != 0 ? AnimationClip::Key::kCubic : AnimationClip::Key::kLinear );
}

void AnimationClip::Curve::SetInterpolation( u64 index, i32 interpolation )
{
	if( index >= keys.size() )
		return;

	// Note: kConstantNext and kTangentAuto share a bit, so a constant key drops it to hold its own value
	i32& flags = keys[index].flags;
	flags      = ( flags & ~AnimationClip::Key::kInterpolation ) | interpolation;
	if( interpolation == AnimationClip::Key::kConstant )
	{
		flags &= ~AnimationClip::Key::kConstantNext;
	}
	else if( interpolation == AnimationClip::Key::kCubic && ( flags & AnimationClip::Key::kTangentUser ) == 0 )
	{
		flags |= AnimationClip::Key::kTangentAuto;
	}
}

bool AnimationClip::Curve::MoveKey( u64 index, i64 time, float value )
{
	if( index >= keys.size() )
		return false;

	if( index > 0 )
	{
		time = std::max( time, keys[index - 1].time + 1 );
	}
	if( index + 1 < keys.size() )
	{
		time = std::min( time, keys[index + 1].time - 1 );
	}
	keys[index].time  = time;
	keys[index].value = value;
	return true;
}

u64 AnimationClip::Curve::InsertKey( i64 time )
{
	const auto nextIt = std::lower_bound( keys.begin(), keys.end(), time, []( const AnimationClip::Key& key, i64 value ) { return key.time < value; } );
	const u64  index  = static_cast<u64>( nextIt - keys.begin() );
	if( nextIt != keys.end() && nextIt->time == time )
		return index;

	AnimationClip::Key key{ time, Sample( time ), AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto };
	if( index == 0 || index == keys.size() )
	{
		if( !keys.empty() )
		{
			key.flags = keys[index == 0 ? 0 : index - 1].flags;
			key.data  = keys[index == 0 ? 0 : index - 1].data;
		}
		keys.insert( keys.begin() + static_cast<i64>( index ), key );
		return index;
	}

	// Note: Auto slopes depend on the keys around, so both neighbors keep theirs as their own first, keeping the shape
	const i64    step  = std::max<i64>( ( keys[index].time - keys[index - 1].time ) / 1000, 1 );
	const double slope = static_cast<double>( Sample( time + step ) - Sample( time - step ) ) / ( 2.0 * static_cast<double>( step ) ) * static_cast<double>( AnimationClip::kTicksPerSecond );
	SetSlopes( index - 1, GetArrivingSlope( index - 1 ), GetLeavingSlope( index - 1 ) );
	SetSlopes( index, GetArrivingSlope( index ), GetLeavingSlope( index ) );

	AnimationClip::Key& previous = keys[index - 1];
	key.flags                    = previous.flags & ~AnimationClip::Key::kTangentBreak;
	key.data                     = { static_cast<float>( slope ), previous.data[1], previous.data[2], previous.data[3] };
	previous.data[1]             = static_cast<float>( slope );
	keys.insert( keys.begin() + static_cast<i64>( index ), key );
	return index;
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

const AnimationClip* AnimationLibrary::FindClip( std::string_view name ) const
{
	for( const AnimationClip& clip : clips )
	{
		if( clip.name == name )
			return &clip;
	}
	return nullptr;
}

void AnimationLibrary::Sample( const AnimationClip* clip, double seconds, const SkeletonData& skeletonData, Skeleton& skeleton ) const
{
	skeleton.ResetLocals( skeletonData );
	if( clip == nullptr )
		return;

	const i64 time = clip->GetTime( seconds );
	for( const AnimationClip::Layer& layer : clip->layers )
	{
		for( const AnimationClip::Channel& channel : layer.channels )
		{
			if( channel.bone >= skeleton.GetBoneCount() )
				continue;

			const Vec3 value = channel.Sample( time );
			switch( channel.target )
			{
			case AnimationClip::Target::Position:
				skeleton.SetLocalPosition( channel.bone, value );
				break;
			case AnimationClip::Target::Rotation:
			{
				const Matrix44 rotation = MakeEulerRotation( value, channel.rotationOrder );
				skeleton.SetLocalRotation( channel.bone, GetQuatFromMatrix33( Matrix33( Vec3( rotation.col[0] ), Vec3( rotation.col[1] ), Vec3( rotation.col[2] ) ) ) );
				break;
			}
			case AnimationClip::Target::Scale:
				skeleton.SetLocalScale( channel.bone, value );
				break;
			}
		}
	}
}
