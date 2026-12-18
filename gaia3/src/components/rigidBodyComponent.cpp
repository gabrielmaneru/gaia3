#include "rigidBodyComponent.h"

#include <editor/inspector.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <physics/collider/sphereCollider.h>
#include <scene/level.h>

RTTI_DEFINE_COMP( RigidBodyComponent,
                  RTTI_PROPERTY( m_Type ),
                  RTTI_PROPERTY( m_Mass ),
                  RTTI_PROPERTY( m_InitialLinearVelocity ),
                  RTTI_PROPERTY( m_InitialAngularVelocity ),
                  RTTI_PROPERTY( m_bLockedX ),
                  RTTI_PROPERTY( m_bLockedY ),
                  RTTI_PROPERTY( m_bLockedZ ) )

void RigidBodyComponent::OnAddComponent()
{
	Subscribe( GetOwner(), &RigidBodyComponent::OnTransformChanged );
	Subscribe( GetOwner(), &RigidBodyComponent::OnColliderChanged );

	PlaceAtEntity();
	GetOwner()->GetLevel()->GetPhysicsWorld().AddBody( this );

	OnColliderChanged( ColliderChanged{ GetOwner()->GetComponent<ColliderComponent>() } );
}

void RigidBodyComponent::OnRemoveComponent()
{
	if( ColliderComponent* collider = GetOwner()->GetComponent<ColliderComponent>() )
	{
		collider->AttachBody( nullptr );
	}
	GetOwner()->GetLevel()->GetPhysicsWorld().RemoveBody( this );
}

void RigidBodyComponent::OnPropertyChanged( std::string_view propertyName )
{
	SetLockedRotation( m_bLockedX, m_bLockedY, m_bLockedZ );
	UpdateMass( GetOwner()->GetComponent<ColliderComponent>() );
}

void RigidBodyComponent::DrawInspector()
{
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
		SetLockedRotation( m_bLockedX, m_bLockedY, m_bLockedZ );
	}

	if( m_Type == BodyType::Static )
		return;

	// Note: The ones it starts with, and once it is simulated the ones it has
	Vec3& linearVelocity  = HasSimulated() ? m_LinearVelocity : m_InitialLinearVelocity;
	Vec3& angularVelocity = HasSimulated() ? m_AngularVelocity : m_InitialAngularVelocity;
	Inspector::EditVec3( "LinearVelocity", linearVelocity );

	Vec3 degrees( ToDegrees( angularVelocity.x ), ToDegrees( angularVelocity.y ), ToDegrees( angularVelocity.z ) );
	if( Inspector::EditVec3( "AngularVelocity", degrees, 1.0f ) )
	{
		angularVelocity = Vec3( ToRadians( degrees.x ), ToRadians( degrees.y ), ToRadians( degrees.z ) );
		SetAngularVelocity( m_AngularVelocity );
	}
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

void RigidBodyComponent::OnFirstStep()
{
	m_LinearVelocity += m_InitialLinearVelocity;
	SetAngularVelocity( m_AngularVelocity + m_InitialAngularVelocity );
}

void RigidBodyComponent::OnInterpolatedPoseChanged()
{
	m_bMovingEntity = true;
	GetOwner()->SetTransform( ScaledTransform( GetInterpolatedPose() * Inverse( m_LocalPose ), GetOwner()->GetScale() ) );
	m_bMovingEntity = false;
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
	const RigidTransform localPose = event.collider != nullptr ? event.collider->GetScaledLocalPose() : RigidTransform();
	if( localPose != m_LocalPose )
	{
		MovePose( Inverse( m_LocalPose ) * localPose );
		m_LocalPose = localPose;

		// Note: Again from the entity, so many small changes don't add up their rounding
		PlaceAtEntity();
	}

	if( event.collider != nullptr )
	{
		event.collider->AttachBody( this );
	}
	UpdateMass( event.collider );
}

void RigidBodyComponent::UpdateMass( const ColliderComponent* collider )
{
	constexpr float kMinMass = 0.001f;
	const float     mass     = Max( m_Mass, kMinMass );

	// Note: Without a collider it turns like a sphere one unit across
	const SphereCollider sphere;
	SetMassProperties( mass, collider != nullptr ? collider->GetCollider().GetMassProperties() : sphere.GetMassProperties() );
}

void RigidBodyComponent::PlaceAtEntity()
{
	RigidTransform pose( GetOwner()->GetTransform() );
	pose.rotation = NormalizeSafe( pose.rotation );
	Place( pose * m_LocalPose );

	// Note: It moves with the body, unless it is being removed
	ColliderComponent* collider = GetOwner()->GetComponent<ColliderComponent>();
	if( collider != nullptr && collider->GetCollider().GetBody() == this )
	{
		collider->PlaceAtEntity();
	}
}
