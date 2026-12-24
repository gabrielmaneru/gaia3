#include "poseBlending.h"

#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

void BlendPoses( const SkeletonPose& from, const SkeletonPose& to, float weight, SkeletonPose& outPose )
{
	GAIA_ASSERT( from.bones.size() == to.bones.size() );

	// Note: Blending rounds, and the ends have to be exactly each pose
	if( weight <= 0.0f )
	{
		outPose = from;
		return;
	}
	if( weight >= 1.0f )
	{
		outPose = to;
		return;
	}

	outPose.bones.resize( from.bones.size() );
	for( size_t i = 0; i < from.bones.size(); ++i )
	{
		const ScaledTransform& a = from.bones[i];
		const ScaledTransform& b = to.bones[i];
		outPose.bones[i]         = ScaledTransform( Lerp( a.position, b.position, weight ), Lerp( a.rotation, b.rotation, weight ), Lerp( a.scale, b.scale, weight ) );
	}
}
