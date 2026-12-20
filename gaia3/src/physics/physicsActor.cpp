#include "physicsActor.h"

#include <core/containers.h>
#include <core/log.h>
#include <math/conversions.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/scaledTransform.h>
#include <math/vectorTransforms.h>
#include <physics/colliderData.h>
#include <physics/contacts/contacts.h>
#include <physics/physicsEntity.h>
#include <physics/physicsWorld.h>

PhysicsActor::PhysicsActor( PhysicsWorld& world )
    : m_World( world )
{
	m_Bodies.push_back( new_unique<RigidBody>() );
}

void PhysicsActor::LeaveWorld()
{
	RemoveColliders();
	for( const unique<RigidBody>& body : m_Bodies )
	{
		m_World.RemoveBody( *body );
	}
}

void PhysicsActor::SetCollider( unique<Collider> collider )
{
	std::vector<unique<Collider>> colliders;
	colliders.push_back( std::move( collider ) );
	SetColliders( std::move( colliders ) );
}

void PhysicsActor::SetColliders( std::vector<unique<Collider>> colliders )
{
	RemoveColliders();
	m_Colliders = std::move( colliders );
	UpdateBodies();
	for( const unique<Collider>& collider : m_Colliders )
	{
		m_World.AddCollider( collider.get() );
	}
	UpdateMass();
}

void PhysicsActor::RemoveColliders()
{
	for( const unique<Collider>& collider : m_Colliders )
	{
		m_World.RemoveCollider( collider.get() );
	}
	m_Colliders.clear();
}

void PhysicsActor::UpdateShape()
{
	UpdateBodies();
	UpdateColliderPosesAndWake();
	UpdateMass();
}

void PhysicsActor::UpdateBodies()
{
	const u32 count = Max( GetColliderCount(), 1u );
	RemoveJointsBetweenBodies();
	for( u32 i = 1; i < GetBodyCount(); ++i )
	{
		m_World.WakeTouching( GetBody( i ) );
		if( i >= count )
		{
			m_World.RemoveBody( GetBody( i ) );
		}
	}
	m_Bodies.resize( Min( GetBodyCount(), count ) );
	while( GetBodyCount() < count )
	{
		m_Bodies.push_back( new_unique<RigidBody>() );
	}

	for( u32 i = 1; i < count; ++i )
	{
		GetBody( i ).StartAs( GetBody() );
	}
	for( u32 i = 0; i < GetColliderCount(); ++i )
	{
		m_Colliders[i]->SetBody( m_Bodies[i].get() );
		m_Colliders[i]->m_Actor     = this;
		m_Colliders[i]->m_BodyIndex = i;
	}
	m_IgnoredPairs.clear();
	m_bBodiesMoved = true;
}

void PhysicsActor::WakeAround()
{
	for( const unique<Collider>& collider : m_Colliders )
	{
		m_World.WakeAround( *collider );
	}
}

void PhysicsActor::KeepJoint( unique<Joint> joint )
{
	GAIA_ASSERT( HasBody( joint->GetFirst() ) || HasBody( joint->GetSecond() ) );
	joint->WakeBodies();
	m_Joints.push_back( std::move( joint ) );
}

void PhysicsActor::RemoveJoint( Joint& joint )
{
	joint.WakeBodies();
	std::erase_if( m_Joints, [&joint]( const unique<Joint>& other ) { return other.get() == &joint; } );
}

void PhysicsActor::RemoveJointsBetweenBodies()
{
	for( u32 i = GetJointCount(); i > 0; --i )
	{
		Joint& joint = GetJoint( i - 1 );
		if( HasBody( joint.GetFirst() ) && HasBody( joint.GetSecond() ) )
		{
			RemoveJoint( joint );
		}
	}
}

void PhysicsActor::RemoveJointsOf( const RigidBody& body )
{
	for( u32 i = GetJointCount(); i > 0; --i )
	{
		Joint& joint = GetJoint( i - 1 );
		if( joint.GetFirst() == &body || joint.GetSecond() == &body )
		{
			RemoveJoint( joint );
		}
	}
	for( u64 i = m_Children.size(); i > 0; --i )
	{
		const ActorChild& child = m_Children[i - 1];
		if( child.joint->GetFirst() == &body || child.joint->GetSecond() == &body )
		{
			RemoveChild( *child.actor );
		}
	}
}

void PhysicsActor::MoveJointsToWorld( const RigidTransform& movement )
{
	for( const unique<Joint>& joint : m_Joints )
	{
		if( joint->GetFirst() == nullptr )
		{
			joint->SetFirstFrame( movement * joint->GetFirstFrame() );
		}
		if( joint->GetSecond() == nullptr )
		{
			joint->SetSecondFrame( movement * joint->GetSecondFrame() );
		}
	}
}

bool PhysicsActor::CanAddChild( const PhysicsActor& child ) const
{
	if( child.m_Parent != nullptr )
		return false;

	for( const PhysicsActor* actor = this; actor != nullptr; actor = actor->m_Parent )
	{
		if( actor == &child )
			return false;
	}
	return true;
}

void PhysicsActor::KeepChild( PhysicsActor& child, unique<Joint> joint )
{
	const bool bCanAdd = CanAddChild( child );
	GAIA_ASSERT( bCanAdd );
	GAIA_ASSERT( HasBody( joint->GetFirst() ) && child.HasBody( joint->GetSecond() ) );
	if( !bCanAdd )
	{
		KeepJoint( std::move( joint ) );
		return;
	}

	joint->WakeBodies();
	m_Children.push_back( { &child, std::move( joint ) } );
	child.m_Parent = this;
}

void PhysicsActor::RemoveChild( PhysicsActor& child )
{
	GAIA_ASSERT( child.m_Parent == this );
	if( child.m_Parent != this )
		return;

	child.GetParentJoint()->WakeBodies();
	child.m_Parent = nullptr;
	std::erase_if( m_Children, [&child]( const ActorChild& other ) { return other.actor == &child; } );
}

Joint* PhysicsActor::GetParentJoint() const
{
	if( m_Parent == nullptr )
		return nullptr;

	for( const ActorChild& child : m_Parent->m_Children )
	{
		if( child.actor == this )
			return child.joint.get();
	}
	return nullptr;
}

bool PhysicsActor::HasBody( const RigidBody* body ) const
{
	for( const unique<RigidBody>& own : m_Bodies )
	{
		if( own.get() == body )
			return true;
	}
	return false;
}

void PhysicsActor::IgnoreOverlaps()
{
	for( u32 i = 0; i < GetColliderCount(); ++i )
	{
		for( u32 j = i + 1; j < GetColliderCount(); ++j )
		{
			if( AreTouching( GetCollider( i ), GetCollider( j ) ) )
			{
				m_IgnoredPairs.push_back( { &GetBody( i ), &GetBody( j ) } );
			}
		}
	}
	WakeAround();
}

void PhysicsActor::SetBodyType( BodyType type )
{
	for( const unique<RigidBody>& body : m_Bodies )
	{
		body->SetType( type );
	}

	// Note: Those that can move are in another tree of the world
	UpdateColliderPosesAndWake();
}

void PhysicsActor::SetLockedRotation( bool bX, bool bY, bool bZ )
{
	for( const unique<RigidBody>& body : m_Bodies )
	{
		body->SetLockedRotation( bX, bY, bZ );
	}
}

void PhysicsActor::SetCanSleep( bool bCanSleep )
{
	for( const unique<RigidBody>& body : m_Bodies )
	{
		body->SetCanSleep( bCanSleep );
	}
}

void PhysicsActor::SetMass( float mass )
{
	m_Mass = mass;
	UpdateMass();
}

void PhysicsActor::UpdateMass()
{
	constexpr float kMinMass = 0.001f;

	if( m_Colliders.empty() )
	{
		GetBody().SetMassProperties( Max( m_Mass, kMinMass ), MassProperties() );
		return;
	}

	std::vector<MassProperties> properties;
	float                       volume = 0.0f;
	for( const unique<Collider>& collider : m_Colliders )
	{
		properties.push_back( collider->GetMassProperties() );
		volume += properties.back().volume;
	}
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		const float share = volume > 0.0f ? properties[i].volume / volume : 1.0f / static_cast<float>( GetBodyCount() );
		GetBody( i ).SetMassProperties( Max( m_Mass * share, kMinMass ), properties[i] );
	}
}

RigidTransform PhysicsActor::GetPose() const
{
	return GetBody().GetPose() * Inverse( m_LocalPose );
}

RigidTransform PhysicsActor::GetInterpolatedPose() const
{
	return GetBody().GetInterpolatedPose() * Inverse( m_LocalPose );
}

void PhysicsActor::SetInterpolatedPose( const RigidTransform& pose )
{
	const RigidTransform previous = GetBody().GetInterpolatedPose();
	const RigidTransform toFirst  = Inverse( previous );
	GetBody().SetInterpolatedPose( RigidTransform( pose.position, NormalizeSafe( pose.rotation ) ) * m_LocalPose );
	for( u32 i = 1; i < GetBodyCount(); ++i )
	{
		GetBody( i ).SetInterpolatedPose( GetBody().GetInterpolatedPose() * toFirst * GetBody( i ).GetInterpolatedPose() );
	}

	// Note: Only when it really moves, or setting the same pose many times would add up the rounding
	if( GetBody().GetInterpolatedPose() != previous )
	{
		MoveJointsToWorld( GetBody().GetInterpolatedPose() * toFirst );
	}
	m_bBodiesMoved = true;
	UpdateColliderPosesAndWake();
}

void PhysicsActor::SetLocalPose( const RigidTransform& pose )
{
	GetBody().MovePose( Inverse( m_LocalPose ) * pose );
	m_LocalPose = pose;
	UpdateColliderPosesAndWake();
}

void PhysicsActor::UpdateColliderPosesAndWake()
{
	for( const unique<Collider>& collider : m_Colliders )
	{
		m_World.UpdateColliderPoseAndWake( collider.get() );
	}
}

void PhysicsActor::SetVelocity( const Vec3& linear, const Vec3& angular )
{
	const Vec3 centroid = GetCentroid();
	for( const unique<RigidBody>& body : m_Bodies )
	{
		body->SetLinearVelocity( linear + Cross( angular, body->GetCentroid() - centroid ) );
		body->SetAngularVelocity( angular );
	}
}

void PhysicsActor::SetInitialVelocity( const Vec3& linear, const Vec3& angular )
{
	m_InitialLinearVelocity  = linear;
	m_InitialAngularVelocity = angular;
}

Vec3 PhysicsActor::GetCentroid() const
{
	// Note: From the first one, so without others it is exactly its own
	const Vec3 first  = GetBody().GetCentroid();
	Vec3       offset = Vec3::V_Zero;
	float      mass   = 0.0f;
	for( const unique<RigidBody>& body : m_Bodies )
	{
		offset += ( body->GetCentroid() - first ) * Scalar( body->GetMass() );
		mass += body->GetMass();
	}
	return first + offset / Scalar( mass );
}

void PhysicsActor::StartSimulating()
{
	for( const unique<RigidBody>& body : m_Bodies )
	{
		if( body->HasSimulated() || body->GetType() == BodyType::Static )
			continue;

		body->m_bSimulated = true;
		const Vec3 turning = Cross( m_InitialAngularVelocity, body->GetCentroid() - GetCentroid() );
		body->SetLinearVelocity( body->GetLinearVelocity() + m_InitialLinearVelocity + turning );
		body->SetAngularVelocity( body->GetAngularVelocity() + m_InitialAngularVelocity );
	}
}

void PhysicsActor::InterpolateBodyPoses( float stepFraction )
{
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		if( GetBody( i ).InterpolatePose( stepFraction ) )
		{
			m_bPoseChanged = m_bPoseChanged || i == 0;
			m_bBodiesMoved = true;
		}
	}
}

void PhysicsActor::UpdateEntityPoseFromBody()
{
	if( !m_bPoseChanged || m_Entity == nullptr )
		return;

	m_bPoseChanged = false;
	m_Entity->SetPoseFromPhysics( GetInterpolatedPose() );
}

void PhysicsActor::SetSkeleton( unique<Skeleton> skeleton )
{
	m_Skeleton     = std::move( skeleton );
	m_bBodiesMoved = true;
	UpdateSkeletonPose();
}

void PhysicsActor::SetBones( const std::vector<u32>& bones, const Vec3& scale )
{
	m_Bones      = bones;
	m_BonesScale = scale;
}

bool PhysicsActor::MovesBones() const
{
	for( const u32 bone : m_Bones )
	{
		if( bone != ColliderBody::kNoBone )
			return true;
	}
	return false;
}

void PhysicsActor::UpdateSkeletonPose()
{
	if( m_Skeleton == nullptr )
		return;

	// Todo: Blend both, so a character can go from its animation to a ragdoll and back
	if( MovesBones() )
	{
		UpdateBonePosesFromBodies();
	}
	else
	{
		UpdateBonePosesFromAnimation();
	}
	m_bBodiesMoved = false;
	m_AnimationPose.bones.clear();
}

void PhysicsActor::UpdateBonePosesFromBodies()
{
	// Note: A bone without a body stays as it is at rest from the one above it
	if( m_bBodiesMoved )
	{
		m_Skeleton->SetPose( m_Skeleton->GetData()->GetRestPose(), GetBoneMatricesFromBodies() );
	}
}

void PhysicsActor::UpdateBonePosesFromAnimation()
{
	if( !m_AnimationPose.IsEmpty() )
	{
		m_Skeleton->SetPose( m_AnimationPose );
	}
}

std::vector<BoneMatrix> PhysicsActor::GetBoneMatricesFromBodies() const
{
	const Matrix44 scale = MakeScale( m_BonesScale );
	if( !scale.IsInvertible() )
		return {};

	Skeleton rest;
	rest.SetData( *m_Skeleton->GetData() );

	// Note: How far each body is from its place at rest next to the first one, which the entity goes with, in the model's space
	const Matrix44          unscale = Inverse( scale );
	const RigidTransform    toFirst = m_LocalPose * Inverse( GetBody().GetInterpolatedPose() );
	std::vector<BoneMatrix> boneMatrices;
	for( u32 i = 0; i < GetBodyCount() && i < m_Bones.size(); ++i )
	{
		const u32 bone = m_Bones[i];
		if( bone >= rest.GetBoneCount() )
			continue;

		const RigidTransform moved = toFirst * GetBody( i ).GetInterpolatedPose() * Inverse( m_LocalPose );
		boneMatrices.push_back( { bone, unscale * GetMatrix44FromScaledTransform( ScaledTransform( moved ) ) * scale * rest.GetObjectMatrix( bone ) } );
	}
	return boneMatrices;
}
