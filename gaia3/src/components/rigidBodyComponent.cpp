#include "rigidBodyComponent.h"

#include <editor/inspector.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <scene/level.h>

// Note: The velocities are the ones it starts playing with
RTTI_DEFINE_COMP( RigidBodyComponent,
                  RTTI_PROPERTY( m_Type ),
                  RTTI_PROPERTY( m_Mass ),
                  RTTI_PROPERTY( m_LinearVelocity ),
                  RTTI_PROPERTY( m_AngularVelocity ) )

void RigidBodyComponent::OnAddComponent()
{
	Subscribe( GetOwner(), &RigidBodyComponent::OnTransformChanged );
	Subscribe( GetOwner(), &RigidBodyComponent::OnColliderChanged );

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
	UpdateShape( GetOwner()->GetComponent<ColliderComponent>() );
}

void RigidBodyComponent::DrawInspector()
{
	int type = static_cast<int>( m_Type );
	if( Inspector::EditOption( "Type", type, { "Static", "Kinematic", "Dynamic" } ) )
	{
		m_Type = static_cast<BodyType>( type );
	}

	if( m_Type == BodyType::Dynamic && Inspector::EditFloat( "Mass", m_Mass ) )
	{
		SetMass( m_Mass );
	}

	if( m_Type == BodyType::Static )
		return;

	Inspector::EditVec3( "LinearVelocity", m_LinearVelocity );

	Vec3 degrees( ToDegrees( m_AngularVelocity.x ), ToDegrees( m_AngularVelocity.y ), ToDegrees( m_AngularVelocity.z ) );
	if( Inspector::EditVec3( "AngularVelocity", degrees, 1.0f ) )
	{
		m_AngularVelocity = Vec3( ToRadians( degrees.x ), ToRadians( degrees.y ), ToRadians( degrees.z ) );
	}
}

void RigidBodyComponent::SetMass( float mass )
{
	m_Mass = mass;

	// Note: Before the component is on an entity, OnAddComponent does it instead
	if( HasOwner() )
	{
		UpdateShape( GetOwner()->GetComponent<ColliderComponent>() );
	}
}

void RigidBodyComponent::OnInterpolatedPoseChanged()
{
	RigidTransform pose = GetInterpolatedPose();
	pose.position       = TransformPoint( pose, -m_LocalCenter );

	m_bMovingEntity = true;
	GetOwner()->SetTransform( ScaledTransform( pose, GetOwner()->GetScale() ) );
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
	if( event.collider != nullptr )
	{
		event.collider->AttachBody( this );
	}
	UpdateShape( event.collider );
}

void RigidBodyComponent::UpdateShape( const ColliderComponent* collider )
{
	// Note: Without a collider it turns like a sphere one unit across
	ColliderShape shape;
	shape.type = ColliderType::Sphere;
	if( collider != nullptr )
	{
		shape = collider->GetShape();
	}

	constexpr float kMinMass = 0.001f;
	const float     mass     = Max( m_Mass, kMinMass );
	SetMassAndInertia( mass, shape.GetInertia( mass ) );

	m_LocalCenter = shape.center;
	PlaceAtEntity();
}

void RigidBodyComponent::PlaceAtEntity()
{
	RigidTransform pose( GetOwner()->GetTransform() );
	pose.rotation = NormalizeSafe( pose.rotation );
	pose.position = TransformPoint( pose, m_LocalCenter );
	Place( pose );

	// Note: It moves with the body, unless it is being removed
	ColliderComponent* collider = GetOwner()->GetComponent<ColliderComponent>();
	if( collider != nullptr && collider->GetBody() == this )
	{
		GetOwner()->GetLevel()->GetPhysicsWorld().UpdateCollider( collider );
	}
}
