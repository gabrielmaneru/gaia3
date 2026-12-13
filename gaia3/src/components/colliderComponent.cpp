#include "colliderComponent.h"

#include <core/app.h>
#include <core/log.h>
#include <editor/inspector.h>
#include <gfx/model.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <physics/colliderAsset.h>
#include <physics/collisionHull.h>
#include <physics/collisionMesh.h>
#include <scene/level.h>

#include <math.h>
#include <string>
#include <vector>

namespace
{
std::vector<std::string> MakeFlagNames()
{
	std::vector<std::string> names;
	for( u32 flag = 0; flag < CollisionFlags::kCount; ++flag )
	{
		names.push_back( std::to_string( flag ) );
	}
	return names;
}
} // namespace

RTTI_DEFINE_COMP( ColliderComponent,
                  RTTI_PROPERTY( m_Type ),
                  RTTI_PROPERTY( m_Center ),
                  RTTI_PROPERTY( m_Size ),
                  RTTI_PROPERTY( m_Radius ),
                  RTTI_PROPERTY( m_Height ),
                  RTTI_PROPERTY( m_Model ),
                  RTTI_PROPERTY( m_Collider ),
                  RTTI_PROPERTY( m_Friction ),
                  RTTI_PROPERTY( m_Restitution ),
                  RTTI_PROPERTY( m_CollisionFlags ) )

void ColliderComponent::OnAddComponent()
{
	Subscribe( GetOwner(), &ColliderComponent::OnTransformChanged );
	GetOwner()->GetLevel()->GetPhysicsWorld().AddCollider( this );
	UpdateShape();
}

void ColliderComponent::OnRemoveComponent()
{
	GetOwner()->GetLevel()->GetPhysicsWorld().RemoveCollider( this );
	SetBody( nullptr );
	GetOwner()->Trigger( ColliderChanged() );
}

void ColliderComponent::OnPropertyChanged( std::string_view propertyName )
{
	UpdateShape();
}

void ColliderComponent::DrawInspector()
{
	int  type     = static_cast<int>( m_Type );
	bool bChanged = Inspector::EditOption( "Type", type, { "Sphere", "Box", "Capsule", "Mesh", "Hull" } );
	m_Type        = static_cast<ColliderType>( type );

	constexpr float kSpeed = 0.01f;
	bChanged |= Inspector::EditVec3( "Center", m_Center, kSpeed );
	if( m_Type == ColliderType::Box )
	{
		bChanged |= Inspector::EditVec3( "Size", m_Size, kSpeed );
	}
	else if( m_Type == ColliderType::Mesh )
	{
		std::string modelName = m_Model.GetName();
		if( Inspector::EditResource( "Model", GetTypeId<Model>(), modelName ) )
		{
			m_Model.SetName( modelName );
			bChanged = true;
		}
	}
	else if( m_Type == ColliderType::Hull )
	{
		std::string colliderName = m_Collider.GetName();
		if( Inspector::EditResource( "Collider", GetTypeId<ColliderAsset>(), colliderName ) )
		{
			m_Collider.SetName( colliderName );
			bChanged = true;
		}
		Inspector::ShowNote( "Hulls don't touch anything yet" );
	}
	else
	{
		bChanged |= Inspector::EditFloat( "Radius", m_Radius, kSpeed );
	}

	if( m_Type == ColliderType::Capsule )
	{
		bChanged |= Inspector::EditFloat( "Height", m_Height, kSpeed );
	}

	if( bChanged )
	{
		UpdateShape();
	}

	if( m_CollisionFlags.resolve != 0 )
	{
		Inspector::EditSlider( "Friction", m_Friction, 0.0f, 1.0f );
		Inspector::EditSlider( "Restitution", m_Restitution, 0.0f, 1.0f );
	}

	// Note: A type moves from one response to the other, and is ignored in neither
	static const std::vector<std::string> flagNames = MakeFlagNames();
	Inspector::EditFlags( "Types", m_CollisionFlags.types, flagNames );
	if( Inspector::EditFlags( "Resolve", m_CollisionFlags.resolve, flagNames ) )
	{
		m_CollisionFlags.detect &= ~m_CollisionFlags.resolve;
	}
	if( Inspector::EditFlags( "Detect", m_CollisionFlags.detect, flagNames ) )
	{
		m_CollisionFlags.resolve &= ~m_CollisionFlags.detect;
	}
}

void ColliderComponent::SetSphere( float radius )
{
	m_Type   = ColliderType::Sphere;
	m_Radius = radius;
	UpdateShape();
}

void ColliderComponent::SetBox( const Vec3& size )
{
	m_Type = ColliderType::Box;
	m_Size = size;
	UpdateShape();
}

void ColliderComponent::SetCapsule( float radius, float height )
{
	m_Type   = ColliderType::Capsule;
	m_Radius = radius;
	m_Height = height;
	UpdateShape();
}

void ColliderComponent::SetMesh( std::string_view modelName )
{
	m_Type = ColliderType::Mesh;
	m_Model.SetName( modelName );
	UpdateShape();
}

void ColliderComponent::SetHull( std::string_view colliderName )
{
	m_Type = ColliderType::Hull;
	m_Collider.SetName( colliderName );
	UpdateShape();
}

void ColliderComponent::SetCenter( const Vec3& center )
{
	m_Center = center;
	UpdateShape();
}

ColliderShape ColliderComponent::MakeShape()
{
	// Note: A shape of no size has no inertia
	constexpr float kMinSize = 0.001f;

	const Vec3  entityScale = GetOwner()->GetScale();
	const Vec3  scale       = Max( entityScale, -entityScale );
	const float acrossScale = Max( scale.x, scale.z );
	const float radiusScale = m_Type == ColliderType::Sphere ? Max( acrossScale, scale.y ) : acrossScale;

	ColliderShape shape;
	shape.type       = m_Type;
	shape.center     = m_Center * entityScale;
	shape.halfSize   = Max( m_Size * scale * Scalar( 0.5f ), Vec3( kMinSize, kMinSize, kMinSize ) );
	shape.radius     = Max( m_Radius * radiusScale, kMinSize );
	shape.halfHeight = Max( m_Height * scale.y * 0.5f - shape.radius, 0.0f );

	if( m_Type == ColliderType::Mesh )
	{
		if( !m_Model.Resolve( App::GetSession().GetResourceManager() ) )
		{
			GAIA_ERROR( "ColliderComponent: failed to load {}", m_Model.GetName() );
		}

		if( m_Model.Get() != nullptr )
		{
			const TriangleBvh& triangles = m_Model.Get()->GetTriangles();
			shape.mesh                   = new_shared<CollisionMesh>( triangles.GetPositions(), triangles.GetIndices(), entityScale );
			shape.halfSize               = Max( shape.mesh->GetBounds().GetSize() * Scalar( 0.5f ), Vec3( kMinSize, kMinSize, kMinSize ) );
		}
	}
	else if( m_Type == ColliderType::Hull )
	{
		if( !m_Collider.Resolve( App::GetSession().GetResourceManager() ) )
		{
			GAIA_ERROR( "ColliderComponent: failed to load {}", m_Collider.GetName() );
		}

		if( m_Collider.Get() != nullptr )
		{
			shape.hull     = new_shared<CollisionHull>( m_Collider.Get()->GetHulls(), entityScale );
			shape.center   = shape.center + shape.hull->GetMass().center;
			shape.rotation = shape.hull->GetMass().axes;
		}
	}
	return shape;
}

void ColliderComponent::AttachBody( RigidBody* body )
{
	SetBody( body );
	if( HasOwner() )
	{
		PlaceAtEntity();
	}
}

Entity* ColliderComponent::GetEntity( const Collider* collider )
{
	const ColliderComponent* component = dynamic_cast<const ColliderComponent*>( collider );
	return component != nullptr ? component->GetOwner() : nullptr;
}

void ColliderComponent::OnCollisionStarted( Collider& other )
{
	if( const Entity* entity = GetEntity( &other ) )
	{
		GetOwner()->QueueEvent( CollisionStarted{ entity->GetId() } );
	}
}

void ColliderComponent::OnCollisionEnded( Collider& other )
{
	if( const Entity* entity = GetEntity( &other ) )
	{
		GetOwner()->QueueEvent( CollisionEnded{ entity->GetId() } );
	}
}

void ColliderComponent::OnTransformChanged( const TransformChanged& event )
{
	if( event.prevTransform.scale != event.newTransform.scale )
	{
		UpdateShape();
	}
	else if( GetBody() == nullptr )
	{
		PlaceAtEntity();
	}
}

void ColliderComponent::UpdateShape()
{
	// Note: Before the component is on an entity, OnAddComponent does it instead
	if( HasOwner() )
	{
		SetShape( MakeShape() );
		PlaceAtEntity();
		GetOwner()->Trigger( ColliderChanged{ this } );
	}
}

void ColliderComponent::PlaceAtEntity()
{
	RigidTransform pose( GetOwner()->GetTransform() );
	pose.rotation = NormalizeSafe( pose.rotation );
	SetPose( pose * GetShape().GetLocalPose() );
	GetOwner()->GetLevel()->GetPhysicsWorld().UpdateCollider( this );
}
