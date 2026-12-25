#include "poseBlending.h"

#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/system/log.h>

#include <utility>

namespace
{
// Note: Only that dof of the result means something
ScaledTransform BlendDof( DofKind kind, const ScaledTransform& from, const ScaledTransform& to, float weight )
{
	ScaledTransform blended;
	switch( kind )
	{
	case DofKind::Position:
		blended.position = Lerp( from.position, to.position, weight );
		break;
	case DofKind::Rotation:
		blended.rotation = Lerp( from.rotation, to.rotation, weight );
		break;
	case DofKind::Scale:
		blended.scale = Lerp( from.scale, to.scale, weight );
		break;
	}
	return blended;
}
} // namespace

void BlendPoses( const AnimationPose& from, const AnimationPose& to, float weight, AnimationPose& outPose )
{
	GAIA_ASSERT( from.GetBoneCount() == to.GetBoneCount() );

	// Note: Blending rounds, and the ends have to be exactly each pose
	if( weight <= 0.0f || weight >= 1.0f )
	{
		outPose = weight <= 0.0f ? from : to;
		return;
	}

	// Note: A dof that only one wrote has in the other the value of the pose under both
	AnimationPose blended = from;
	for( const DofId id : DofSet::GetUnion( from.GetWritten(), to.GetWritten() ) )
	{
		const u32 bone = GetDofBone( id );
		blended.Write( id, BlendDof( GetDofKind( id ), from.GetValues( bone ), to.GetValues( bone ), weight ) );
	}
	outPose = std::move( blended );
}
