#include "animationPose.h"

#include <core/system/log.h>

AnimationPose::AnimationPose( const DofData& dofData )
    : m_Values( dofData.defaults )
{
}

AnimationPose AnimationPose::GetEmptyOver() const
{
	AnimationPose pose;
	pose.m_Values = m_Values;
	return pose;
}

void AnimationPose::Write( DofId id, const ScaledTransform& values )
{
	const u32 bone = GetDofBone( id );
	GAIA_ASSERT( bone < GetBoneCount() );
	switch( GetDofKind( id ) )
	{
	case DofKind::Position:
		m_Values[bone].position = values.position;
		break;
	case DofKind::Rotation:
		m_Values[bone].rotation = values.rotation;
		break;
	case DofKind::Scale:
		m_Values[bone].scale = values.scale;
		break;
	}
	m_Written.Add( id );
}

void AnimationPose::WriteOver( const AnimationPose& other )
{
	WriteOver( other, other.GetWritten() );
}

void AnimationPose::WriteOver( const AnimationPose& other, const DofSet& mask )
{
	GAIA_ASSERT( GetBoneCount() == other.GetBoneCount() );
	for( const DofId id : DofSet::GetIntersection( other.GetWritten(), mask ) )
	{
		Write( id, other.GetValues( GetDofBone( id ) ) );
	}
}
