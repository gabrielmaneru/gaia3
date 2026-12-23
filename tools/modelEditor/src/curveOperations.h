#pragma once

#include <core/model/animationClip.h>
#include <core/system/types.h>

// The animation panel's edits on the keys of a curve
namespace CurveOperations
{
// Note: The arriving slope is stored on the key before, so the curve only changes around this key
void SetSlopes( AnimationClip::Curve& curve, u64 index, double arriving, double leaving );

i32  GetInterpolation( const AnimationClip::Curve& curve, u64 index );
void SetInterpolation( AnimationClip::Curve& curve, u64 index, i32 interpolation );

// Note: Worked out from the keys around again
void SetAutoSlopes( AnimationClip::Curve& curve, u64 index );

// Note: Kept between the keys either side
bool MoveKey( AnimationClip::Curve& curve, u64 index, i64 time, float value );

// Note: Keeps the curve's shape, returns the key already there when there is one
u64 InsertKey( AnimationClip::Curve& curve, i64 time );
} // namespace CurveOperations
