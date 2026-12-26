#include "clipSampling.h"

#include <core/math/conversions.h>

void SampleClip( const AnimationClip& clip, double seconds, AnimPose& pose )
{
	const i64 time = clip.GetTime( seconds );
	for( const AnimationClip::Layer& layer : clip.layers )
	{
		for( const AnimationClip::Channel& channel : layer.channels )
		{
			const u32 index = pose.GetClipBone( channel.bone );
			if( index >= pose.GetBoneCount() )
				continue;

			const Vec3      value = channel.Sample( time );
			ScaledTransform bone;
			switch( channel.target )
			{
			case AnimationClip::Target::Position:
				bone.position = value;
				pose.Write( GetDofId( index, DofKind::Position ), bone );
				break;
			case AnimationClip::Target::Rotation:
				bone.rotation = GetQuatFromEuler( value, channel.rotationOrder );
				pose.Write( GetDofId( index, DofKind::Rotation ), bone );
				break;
			case AnimationClip::Target::Scale:
				bone.scale = value;
				pose.Write( GetDofId( index, DofKind::Scale ), bone );
				break;
			}
		}
	}
}
