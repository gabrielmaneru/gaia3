#include "rigidBodyComponent.h"

#include <components/modelComponent.h>
#include <editor/inspector.h>
#include <gfx/model.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/scaledTransform.h>
#include <math/vectorTransforms.h>
#include <physics/collider/sphereCollider.h>
#include <physics/colliderData.h>
#include <physics/contacts/contacts.h>
#include <scene/level.h>

#include <string>

RTTI_DEFINE_COMP( RigidBodyComponent,
                  RTTI_PROPERTY( m_Type ),
                  RTTI_PROPERTY( m_Mass ),
                  RTTI_PROPERTY( m_InitialLinearVelocity ),
                  RTTI_PROPERTY( m_InitialAngularVelocity ),
                  RTTI_PROPERTY( m_bLockedX ),
                  RTTI_PROPERTY( m_bLockedY ),
                  RTTI_PROPERTY( m_bLockedZ ),
                  RTTI_PROPERTY( m_bCanSleep ) )

RigidBodyComponent::RigidBodyComponent()
{
	m_Bodies.push_back( new_unique<EntityBody>( *this ) );
}

void RigidBodyComponent::OnAddComponent()
{
	Subscribe( GetOwner(), &RigidBodyComponent::OnTransformChanged );
	Subscribe( GetOwner(), &RigidBodyComponent::OnColliderChanged );

	UpdateSettings();
	PlaceAtEntity();
	GetOwner()->GetLevel()->GetPhysicsWorld().AddBody( &GetBody() );

	OnColliderChanged( ColliderChanged{ GetOwner()->GetComponent<ColliderComponent>() } );
}

void RigidBodyComponent::OnRemoveComponent()
{
	// Note: With its entity, the collider can be gone already and have no owner
	ColliderComponent* collider = GetOwner()->GetComponent<ColliderComponent>();
	if( collider != nullptr && collider->HasOwner() )
	{
		for( u32 i = 0; i < collider->GetColliderCount(); ++i )
		{
			collider->AttachBody( i, nullptr );
		}
		collider->PlaceAtEntity();
	}
	RemoveOtherBodies();
	GetOwner()->GetLevel()->GetPhysicsWorld().RemoveBody( &GetBody() );
}

void RigidBodyComponent::OnPropertyChanged( std::string_view propertyName )
{
	UpdateSettings();
	UpdateMass( GetOwner()->GetComponent<ColliderComponent>() );
}

void RigidBodyComponent::DrawInspector()
{
	if( GetBodyCount() > 1 )
	{
		const std::string note = std::to_string( GetBodyCount() ) + " bodies and " + std::to_string( GetJointCount() ) + " joints, from its collider";
		Inspector::ShowNote( note.c_str() );
	}

	int type = static_cast<int>( m_Type );
	if( Inspector::EditOption( "Type", type, { "Static", "Kinematic", "Dynamic" } ) )
	{
		SetType( static_cast<BodyType>( type ) );
	}

	if( m_Type == BodyType::Dynamic && Inspector::EditFloat( "Mass", m_Mass ) )
	{
		SetMass( m_Mass );
	}

	if( m_Type == BodyType::Dynamic && Inspector::EditAxes( "LockRotation", m_bLockedX, m_bLockedY, m_bLockedZ ) )
	{
		UpdateSettings();
	}

	if( m_Type == BodyType::Static )
		return;

	if( Inspector::EditBool( "CanSleep", m_bCanSleep ) )
	{
		UpdateSettings();
	}

	// Note: The ones it starts with, and once it is simulated the ones it has
	const bool bSimulated      = GetBody().HasSimulated();
	Vec3       linearVelocity  = bSimulated ? GetBody().GetLinearVelocity() : m_InitialLinearVelocity;
	Vec3       angularVelocity = bSimulated ? GetBody().GetAngularVelocity() : m_InitialAngularVelocity;
	bool       bChanged        = Inspector::EditVec3( "LinearVelocity", linearVelocity );

	Vec3 degrees( ToDegrees( angularVelocity.x ), ToDegrees( angularVelocity.y ), ToDegrees( angularVelocity.z ) );
	if( Inspector::EditVec3( "AngularVelocity", degrees, 1.0f ) )
	{
		angularVelocity = Vec3( ToRadians( degrees.x ), ToRadians( degrees.y ), ToRadians( degrees.z ) );
		bChanged        = true;
	}
	if( !bChanged )
		return;

	if( bSimulated )
	{
		SetVelocity( linearVelocity, angularVelocity );
		return;
	}
	m_InitialLinearVelocity  = linearVelocity;
	m_InitialAngularVelocity = angularVelocity;
}

void RigidBodyComponent::SetType( BodyType type )
{
	m_Type = type;
	UpdateSettings();
}

void RigidBodyComponent::SetLockedRotation( bool bX, bool bY, bool bZ )
{
	m_bLockedX = bX;
	m_bLockedY = bY;
	m_bLockedZ = bZ;
	UpdateSettings();
}

void RigidBodyComponent::SetCanSleep( bool bCanSleep )
{
	m_bCanSleep = bCanSleep;
	UpdateSettings();
}

void RigidBodyComponent::SetMass( float mass )
{
	m_Mass = mass;

	// Note: Before the component is on an entity, OnAddComponent does it instead
	if( HasOwner() )
	{
		UpdateMass( GetOwner()->GetComponent<ColliderComponent>() );
	}
}

void RigidBodyComponent::SetVelocity( const Vec3& linear, const Vec3& angular )
{
	const Vec3 centroid = GetCentroid();
	for( const unique<EntityBody>& body : m_Bodies )
	{
		body->SetLinearVelocity( linear + Cross( angular, body->GetCentroid() - centroid ) );
		body->SetAngularVelocity( angular );
	}
}

Vec3 RigidBodyComponent::GetCentroid() const
{
	// Note: From the first one, so without others it is exactly its own
	const Vec3 first  = GetBody().GetCentroid();
	Vec3       offset = Vec3::V_Zero;
	float      mass   = 0.0f;
	for( const unique<EntityBody>& body : m_Bodies )
	{
		offset += ( body->GetCentroid() - first ) * Scalar( body->GetMass() );
		mass += body->GetMass();
	}
	return first + offset / Scalar( mass );
}

void RigidBodyComponent::OnFirstStep( RigidBody& body )
{
	const Vec3 turning = Cross( m_InitialAngularVelocity, body.GetCentroid() - GetCentroid() );
	body.SetLinearVelocity( body.GetLinearVelocity() + m_InitialLinearVelocity + turning );
	body.SetAngularVelocity( body.GetAngularVelocity() + m_InitialAngularVelocity );
}

void RigidBodyComponent::OnInterpolatedPoseChanged( const RigidBody& body )
{
	m_bBodiesMoved = true;
	if( &body != &GetBody() )
		return;

	m_bMovingEntity = true;
	GetOwner()->SetTransform( ScaledTransform( body.GetInterpolatedPose() * Inverse( m_LocalPose ), GetOwner()->GetScale() ) );
	m_bMovingEntity = false;
}

void RigidBodyComponent::OnWorldUpdated( const RigidBody& body )
{
	if( &body == &GetBody() && PosesBones() )
	{
		PoseBones();
	}
}

void RigidBodyComponent::OnTransformChanged( const TransformChanged& event )
{
	// Note: A change of scale also comes as a ColliderChanged
	if( !m_bMovingEntity )
	{
		PlaceAtEntity();
	}
}

void RigidBodyComponent::OnColliderChanged( const ColliderChanged& event )
{
	ColliderComponent* collider = event.collider;
	if( collider != nullptr )
	{
		for( u32 i = 1; i < collider->GetColliderCount(); ++i )
		{
			collider->AttachBody( i, nullptr );
		}
	}
	RemoveOtherBodies();

	const RigidTransform localPose = collider != nullptr ? collider->GetScaledLocalPose() : RigidTransform();
	if( localPose != m_LocalPose )
	{
		GetBody().MovePose( Inverse( m_LocalPose ) * localPose );
		m_LocalPose = localPose;

		// Note: Again from the entity, so many small changes don't add up their rounding
		PlaceAtEntity();
	}

	if( collider != nullptr )
	{
		collider->AttachBody( 0, &GetBody() );
		AddOtherBodies( *collider );
		collider->PlaceAtEntity();
		AddJoints( *collider );
	}
	UpdateMass( collider );
}

void RigidBodyComponent::AddOtherBodies( ColliderComponent& collider )
{
	for( u32 i = 1; i < collider.GetColliderCount(); ++i )
	{
		m_Bodies.push_back( new_unique<EntityBody>( *this ) );
		GetBody( i ).StartAs( GetBody() );
		GetOwner()->GetLevel()->GetPhysicsWorld().AddBody( &GetBody( i ) );
		collider.AttachBody( i, &GetBody( i ) );
	}
}

void RigidBodyComponent::RemoveOtherBodies()
{
	if( GetBodyCount() == 1 )
		return;

	PhysicsWorld& world = GetOwner()->GetLevel()->GetPhysicsWorld();
	for( const unique<Joint>& joint : m_Joints )
	{
		if( joint->IsInWorld() )
		{
			world.RemoveJoint( joint.get() );
		}
	}
	m_Joints.clear();
	while( GetBodyCount() > 1 )
	{
		world.RemoveBody( m_Bodies.back().get() );
		m_Bodies.pop_back();
	}

	if( ModelComponent* modelComponent = GetOwner()->GetComponent<ModelComponent>() )
	{
		modelComponent->ResetSkeleton();
	}
}

void RigidBodyComponent::AddJoints( const ColliderComponent& collider )
{
	if( GetBodyCount() == 1 )
		return;

	PhysicsWorld& world = GetOwner()->GetLevel()->GetPhysicsWorld();
	for( ColliderJoint joint : collider.GetColliderData()->joints )
	{
		joint.Transform( MakeScale( GetOwner()->GetScale() ) );
		m_Joints.push_back( MakeJoint( joint, &GetBody( joint.first ), &GetBody( joint.second ), GetBody().GetPose() ) );
		world.AddJoint( m_Joints.back().get() );
	}

	// Note: Those that overlap at rest, like two thighs, would never stop pushing each other
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		for( u32 j = i + 1; j < GetBodyCount(); ++j )
		{
			if( AreTouching( collider.GetCollider( i ), collider.GetCollider( j ) ) )
			{
				world.IgnorePair( &GetBody( i ), &GetBody( j ) );
			}
		}
	}
}

void RigidBodyComponent::UpdateMass( const ColliderComponent* collider )
{
	constexpr float kMinMass = 0.001f;

	// Note: Without a collider it turns like a sphere one unit across
	std::vector<MassProperties> properties( GetBodyCount(), SphereCollider().GetMassProperties() );
	float                       volume = 0.0f;
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		if( collider != nullptr )
		{
			properties[i] = collider->GetCollider( i ).GetMassProperties();
		}
		volume += properties[i].volume;
	}
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		const float share = volume > 0.0f ? properties[i].volume / volume : 1.0f / static_cast<float>( GetBodyCount() );
		GetBody( i ).SetMassProperties( Max( m_Mass * share, kMinMass ), properties[i] );
	}
}

void RigidBodyComponent::UpdateSettings()
{
	for( const unique<EntityBody>& body : m_Bodies )
	{
		body->SetType( m_Type );
		body->SetLockedRotation( m_bLockedX, m_bLockedY, m_bLockedZ );
		body->SetCanSleep( m_bCanSleep );
	}
}

void RigidBodyComponent::PlaceAtEntity()
{
	m_bBodiesMoved = true;
	RigidTransform pose( GetOwner()->GetTransform() );
	pose.rotation = NormalizeSafe( pose.rotation );

	// Note: The others stay where they are from the first one
	const RigidTransform toFirst = Inverse( GetBody().GetInterpolatedPose() );
	GetBody().Place( pose * m_LocalPose );
	for( u32 i = 1; i < GetBodyCount(); ++i )
	{
		GetBody( i ).Place( GetBody().GetInterpolatedPose() * toFirst * GetBody( i ).GetInterpolatedPose() );
	}

	// Note: It moves with the body, unless it is being removed
	ColliderComponent* collider = GetOwner()->GetComponent<ColliderComponent>();
	if( collider != nullptr && collider->GetCollider().GetBody() == &GetBody() )
	{
		collider->PlaceAtEntity();
	}
}

void RigidBodyComponent::PoseBones()
{
	ModelComponent* modelComponent = GetOwner()->GetComponent<ModelComponent>();
	const Model*    model          = modelComponent != nullptr ? modelComponent->GetModel() : nullptr;
	if( model == nullptr )
		return;

	// Note: As when they sleep, unless the model changed
	if( !m_bBodiesMoved && modelComponent->GetSkeleton().HasPlacedBones() )
		return;

	m_bBodiesMoved = false;

	// Note: A bone without a body stays as it is at rest from the one above it
	modelComponent->GetSkeleton().ResetLocals( model->GetSkeletonData() );
	modelComponent->GetSkeleton().Pose( model->GetSkeletonData(), GetPlacedBones( model->GetSkeletonData() ) );
}

std::vector<PlacedBone> RigidBodyComponent::GetPlacedBones( const SkeletonData& skeletonData ) const
{
	const ColliderComponent* collider = GetOwner()->GetComponent<ColliderComponent>();
	const ColliderData*      data     = collider != nullptr ? collider->GetColliderData() : nullptr;
	if( !PosesBones() || data == nullptr || !GetOwner()->GetTransform().IsInvertible() )
		return {};

	Skeleton rest;
	rest.Reset( skeletonData );

	// Note: How far each body is from its place at rest next to the first one, which the entity goes with, in the model's space
	const Matrix44          scale   = MakeScale( GetOwner()->GetScale() );
	const Matrix44          unscale = Inverse( scale );
	const RigidTransform    toFirst = m_LocalPose * Inverse( GetBody().GetInterpolatedPose() );
	std::vector<PlacedBone> placedBones;
	for( u32 i = 0; i < GetBodyCount(); ++i )
	{
		const u32 bone = data->bodies[i].bone;
		if( bone >= rest.GetBoneCount() )
			continue;

		const RigidTransform moved = toFirst * GetBody( i ).GetInterpolatedPose() * Inverse( m_LocalPose );
		placedBones.push_back( { bone, unscale * GetMatrix44FromScaledTransform( ScaledTransform( moved ) ) * scale * rest.GetObjectMatrix( bone ) } );
	}
	return placedBones;
}
