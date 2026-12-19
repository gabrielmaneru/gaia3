#include "skeleton.h"

#include <core/log.h>
#include <math/conversions.h>
#include <math/quaternionTransforms.h>

void Skeleton::Reset( const SkeletonData& data )
{
	ResetLocals( data );
	Pose( data );
}

void Skeleton::ResetLocals( const SkeletonData& data )
{
	m_Locals.resize( data.GetBoneCount() );
	for( u64 bone = 0; bone < data.GetBoneCount(); ++bone )
	{
		m_Locals[bone] = data.bones[bone].defaultTransform;
	}
}

void Skeleton::Pose( const SkeletonData& data, const std::vector<PlacedBone>& placedBones )
{
	const u64 boneCount = data.GetBoneCount();
	if( m_Locals.size() != boneCount )
	{
		ResetLocals( data );
	}

	m_bPlacedBones = !placedBones.empty();

	// Note: The step limit stops a broken parent loop
	m_Objects.assign( boneCount, Matrix44() );
	std::vector<bool> bDone( boneCount, false );
	for( const PlacedBone& placed : placedBones )
	{
		if( placed.bone < boneCount )
		{
			m_Objects[placed.bone] = placed.matrix;
			bDone[placed.bone]     = true;
		}
	}
	for( u64 i = 0; i < boneCount; ++i )
	{
		std::vector<u32> chain;
		u32              bone = static_cast<u32>( i );
		while( bone < boneCount && !bDone[bone] && chain.size() <= boneCount )
		{
			chain.push_back( bone );
			bone = data.bones[bone].parent;
		}

		Matrix44 parent = bone < boneCount && bDone[bone] ? m_Objects[bone] : data.rootMatrix;
		for( auto it = chain.rbegin(); it != chain.rend(); ++it )
		{
			if( bDone[*it] )
				continue;

			m_Objects[*it] = parent * GetMatrix44FromScaledTransform( m_Locals[*it] );
			bDone[*it]     = true;
			parent         = m_Objects[*it];
		}
	}
}

void Skeleton::Clear()
{
	m_Locals.clear();
	m_Objects.clear();
	m_bPlacedBones = false;
}

const ScaledTransform& Skeleton::GetLocalTransform( u32 bone ) const
{
	GAIA_ASSERT( bone < m_Locals.size() );
	return m_Locals[bone];
}

void Skeleton::SetLocalTransform( u32 bone, const ScaledTransform& local )
{
	GAIA_ASSERT( bone < m_Locals.size() );
	m_Locals[bone]          = local;
	m_Locals[bone].rotation = Normalize( local.rotation );
}

const Vec3& Skeleton::GetLocalPosition( u32 bone ) const
{
	return GetLocalTransform( bone ).position;
}

void Skeleton::SetLocalPosition( u32 bone, const Vec3& position )
{
	GAIA_ASSERT( bone < m_Locals.size() );
	m_Locals[bone].position = position;
}

const Quat& Skeleton::GetLocalRotation( u32 bone ) const
{
	return GetLocalTransform( bone ).rotation;
}

void Skeleton::SetLocalRotation( u32 bone, const Quat& rotation )
{
	GAIA_ASSERT( bone < m_Locals.size() );
	m_Locals[bone].rotation = Normalize( rotation );
}

const Vec3& Skeleton::GetLocalScale( u32 bone ) const
{
	return GetLocalTransform( bone ).scale;
}

void Skeleton::SetLocalScale( u32 bone, const Vec3& scale )
{
	GAIA_ASSERT( bone < m_Locals.size() );
	m_Locals[bone].scale = scale;
}

const Matrix44& Skeleton::GetObjectMatrix( u32 bone ) const
{
	GAIA_ASSERT( bone < m_Objects.size() );
	return m_Objects[bone];
}
