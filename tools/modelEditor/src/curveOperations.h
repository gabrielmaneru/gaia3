#pragma once

#include <core/model/animationClip.h>
#include <core/system/types.h>

// The edits that the Timeline makes to the keys of a curve
namespace CurveOperations
{
// Note: The slopes at both sides of the key. The arriving one is stored in the previous key. The rest of the curve doesn't change
void SetSlopes( AnimationClip::Curve& curve, u64 index, double arriving, double leaving );

i32  GetInterpolation( const AnimationClip::Curve& curve, u64 index );
void SetInterpolation( AnimationClip::Curve& curve, u64 index, i32 interpolation );

// Note: Makes the slopes automatic again, which computes them from the keys around
void SetAutoSlopes( AnimationClip::Curve& curve, u64 index );

// Note: The key can't go past the ones at its sides
bool MoveKey( AnimationClip::Curve& curve, u64 index, i64 time, float value );

// Note: Keeps the shape of the curve. When there is already a key at that time, only returns its index
u64 InsertKey( AnimationClip::Curve& curve, i64 time );
} // namespace CurveOperations
