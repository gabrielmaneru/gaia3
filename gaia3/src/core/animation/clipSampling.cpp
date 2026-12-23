#include "clipSampling.h"

#include <core/math/conversions.h>
#include <core/math/quaternionTransforms.h>

void SampleClip( const AnimationClip* clip, double seconds, const SkeletonData& skeletonData, SkeletonPose& outPose )
{
	outPose = skeletonData.GetRestPose();
	if( clip == nullptr )
		return;

	const i64 time = clip->GetTime( seconds );
	for( const AnimationClip::Layer& layer : clip->layers )
	{
		for( const AnimationClip::Channel& channel : layer.channels )
		{
			if( channel.bone >= outPose.bones.size() )
				continue;

			ScaledTransform& bone  = outPose.bones[channel.bone];
			const Vec3       value = channel.Sample( time );
			switch( channel.target )
			{
			case AnimationClip::Target::Position:
				bone.position = value;
				break;
			case AnimationClip::Target::Rotation:
			{
				const Matrix44 rotation = GetMatrix44FromEuler( value, channel.rotationOrder );
				bone.rotation           = Normalize( GetQuatFromMatrix33( Matrix33( rotation ) ) );
				break;
			}
			case AnimationClip::Target::Scale:
				bone.scale = value;
				break;
			}
		}
	}
}
