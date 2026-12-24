#include "curveOperations.h"

#include <core/math/mathHelpers.h>

#include <algorithm>

namespace
{
// Note: A constant key keeps that bit, as kTangentAuto is the same one as kConstantNext
void SetUserTangent( AnimationClip::Key& key )
{
	const i32 modes = ( key.flags & AnimationClip::Key::kConstant ) != 0 ? AnimationClip::Key::kTangentTCB : AnimationClip::Key::kTangentAuto | AnimationClip::Key::kTangentTCB;
	key.flags       = ( key.flags & ~modes ) | AnimationClip::Key::kTangentUser;
}
} // namespace

void CurveOperations::SetSlopes( AnimationClip::Curve& curve, u64 index, double arriving, double leaving )
{
	if( index >= curve.keys.size() )
		return;

	// Note: These are read before changing anything
	const double previousLeaving = index > 0 ? curve.GetLeavingSlope( index - 1 ) : 0.0;
	const double nextArriving    = index + 1 < curve.keys.size() ? curve.GetArrivingSlope( index + 1 ) : 0.0;
	if( index > 0 )
	{
		AnimationClip::Key& previous = curve.keys[index - 1];
		SetUserTangent( previous );
		previous.data[0] = static_cast<float>( previousLeaving );
		previous.data[1] = static_cast<float>( arriving );
	}

	AnimationClip::Key& key = curve.keys[index];
	SetUserTangent( key );
	key.data[0] = static_cast<float>( leaving );
	key.data[1] = static_cast<float>( nextArriving );
}

i32 CurveOperations::GetInterpolation( const AnimationClip::Curve& curve, u64 index )
{
	if( index >= curve.keys.size() )
		return AnimationClip::Key::kCubic;

	const i32 flags = curve.keys[index].flags;
	if( ( flags & AnimationClip::Key::kConstant ) != 0 )
		return AnimationClip::Key::kConstant;

	return ( flags & AnimationClip::Key::kCubic ) != 0 ? AnimationClip::Key::kCubic : AnimationClip::Key::kLinear;
}

void CurveOperations::SetInterpolation( AnimationClip::Curve& curve, u64 index, i32 interpolation )
{
	if( index >= curve.keys.size() )
		return;

	// Note: Cleared because kTangentAuto is the same bit as kConstantNext, which would make a constant key take the next value
	i32& flags = curve.keys[index].flags;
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

void CurveOperations::SetAutoSlopes( AnimationClip::Curve& curve, u64 index )
{
	if( index >= curve.keys.size() )
		return;

	AnimationClip::Key& key = curve.keys[index];
	key.flags               = key.flags & ~( AnimationClip::Key::kTangentTCB | AnimationClip::Key::kTangentUser | AnimationClip::Key::kTangentBreak );
	if( ( key.flags & AnimationClip::Key::kConstant ) == 0 )
	{
		key.flags |= AnimationClip::Key::kTangentAuto;
	}
	if( index > 0 && ( curve.keys[index - 1].flags & AnimationClip::Key::kTangentUser ) != 0 )
	{
		curve.keys[index - 1].data[1] = static_cast<float>( curve.GetLeavingSlope( index ) );
	}
}

bool CurveOperations::MoveKey( AnimationClip::Curve& curve, u64 index, i64 time, float value )
{
	if( index >= curve.keys.size() )
		return false;

	if( index > 0 )
	{
		time = Max( time, curve.keys[index - 1].time + 1 );
	}
	if( index + 1 < curve.keys.size() )
	{
		time = Min( time, curve.keys[index + 1].time - 1 );
	}
	curve.keys[index].time  = time;
	curve.keys[index].value = value;
	return true;
}

u64 CurveOperations::InsertKey( AnimationClip::Curve& curve, i64 time )
{
	const auto nextIt = std::lower_bound( curve.keys.begin(), curve.keys.end(), time, []( const AnimationClip::Key& key, i64 value ) { return key.time < value; } );
	const u64  index  = static_cast<u64>( nextIt - curve.keys.begin() );
	if( nextIt != curve.keys.end() && nextIt->time == time )
		return index;

	AnimationClip::Key key{ time, curve.Sample( time ), AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto };
	if( index == 0 || index == curve.keys.size() )
	{
		if( !curve.keys.empty() )
		{
			key.flags = curve.keys[index == 0 ? 0 : index - 1].flags;
			key.data  = curve.keys[index == 0 ? 0 : index - 1].data;
		}
		curve.keys.insert( curve.keys.begin() + static_cast<i64>( index ), key );
		return index;
	}

	// Note: Automatic slopes depend on the keys around, so both neighbors first get theirs as user slopes, to keep the shape of the curve
	const i64    step  = Max<i64>( ( curve.keys[index].time - curve.keys[index - 1].time ) / 1000, 1 );
	const double slope = static_cast<double>( curve.Sample( time + step ) - curve.Sample( time - step ) ) / ( 2.0 * static_cast<double>( step ) ) * static_cast<double>( AnimationClip::kTicksPerSecond );
	SetSlopes( curve, index - 1, curve.GetArrivingSlope( index - 1 ), curve.GetLeavingSlope( index - 1 ) );
	SetSlopes( curve, index, curve.GetArrivingSlope( index ), curve.GetLeavingSlope( index ) );

	AnimationClip::Key& previous = curve.keys[index - 1];
	key.flags                    = previous.flags & ~AnimationClip::Key::kTangentBreak;
	key.data                     = { static_cast<float>( slope ), previous.data[1], previous.data[2], previous.data[3] };
	previous.data[1]             = static_cast<float>( slope );
	curve.keys.insert( curve.keys.begin() + static_cast<i64>( index ), key );
	return index;
}
