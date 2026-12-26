#include "animPose.h"

#include <core/system/log.h>

AnimPose::AnimPose( const DofData& dofData )
    : m_Values( dofData.defaults ), m_ClipBones( dofData.clipBones.empty() ? nullptr : &dofData.clipBones )
{
}

AnimPose AnimPose::GetEmptyOver() const
{
	AnimPose pose;
	pose.m_Values    = m_Values;
	pose.m_ClipBones = m_ClipBones;
	return pose;
}

u32 AnimPose::GetClipBone( u32 bone ) const
{
	if( m_ClipBones == nullptr )
		return bone;

	return bone < m_ClipBones->size() ? ( *m_ClipBones )[bone] : SkeletonData::kNoParent;
}

void AnimPose::Write( DofId id, const ScaledTransform& values )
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

void AnimPose::WriteOver( const AnimPose& other )
{
	WriteOver( other, other.GetWritten() );
}

void AnimPose::WriteOver( const AnimPose& other, const DofSet& mask )
{
	GAIA_ASSERT( GetBoneCount() == other.GetBoneCount() );
	for( const DofId id : DofSet::GetIntersection( other.GetWritten(), mask ) )
	{
		Write( id, other.GetValues( GetDofBone( id ) ) );
	}
}
