#include "colliderComponent.h"

#include <core/app.h>
#include <core/log.h>
#include <editor/inspector.h>
#include <gfx/model.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/colliderAsset.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>
#include <scene/level.h>

#include <math.h>
#include <string>
#include <vector>

namespace
{
// Note: A collider of no size has no inertia
constexpr float kMinSize = 0.001f;

std::vector<std::string> MakeFlagNames()
{
	std::vector<std::string> names;
	for( u32 flag = 0; flag < CollisionFlags::kCount; ++flag )
	{
		names.push_back( std::to_string( flag ) );
	}
	return names;
}

unique<Collider> MakeCollider( ColliderType type )
{
	switch( type )
	{
	case ColliderType::Sphere:
		return new_unique<SphereCollider>();
	case ColliderType::Box:
	case ColliderType::Triangle:
		break;
	case ColliderType::Capsule:
		return new_unique<CapsuleCollider>();
	case ColliderType::Mesh:
		return new_unique<MeshCollider>();
	case ColliderType::Hull:
		return new_unique<HullCollider>();
	case ColliderType::Cylinder:
		return new_unique<CylinderCollider>();
	}
	return new_unique<BoxCollider>();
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
	AddToWorld();
	UpdateShape();
}

void ColliderComponent::OnRemoveComponent()
{
	GetOwner()->GetLevel()->GetPhysicsWorld().RemoveCollider( m_PhysicsCollider.get() );
	m_PhysicsCollider->SetBody( nullptr );
	GetOwner()->Trigger( ColliderChanged() );
}

void ColliderComponent::OnPropertyChanged( std::string_view propertyName )
{
	UpdateSettings();
	UpdateShape();
}

void ColliderComponent::DrawInspector()
{
	int  type     = static_cast<int>( m_Type );
	bool bChanged = Inspector::EditOption( "Type", type, { "Sphere", "Box", "Capsule", "Mesh", "Hull", "Cylinder" } );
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
	}
	else
	{
		bChanged |= Inspector::EditFloat( "Radius", m_Radius, kSpeed );
	}

	if( m_Type == ColliderType::Capsule || m_Type == ColliderType::Cylinder )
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
	UpdateSettings();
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

void ColliderComponent::SetCylinder( float radius, float height )
{
	m_Type   = ColliderType::Cylinder;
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

void ColliderComponent::SetCollisionFlags( const CollisionFlags& flags )
{
	m_CollisionFlags = flags;
	UpdateSettings();
}

void ColliderComponent::SetFriction( float friction )
{
	m_Friction = friction;
	UpdateSettings();
}

void ColliderComponent::SetRestitution( float restitution )
{
	m_Restitution = restitution;
	UpdateSettings();
}

void ColliderComponent::AttachBody( RigidBody* body )
{
	m_PhysicsCollider->SetBody( body );
	if( HasOwner() )
	{
		PlaceAtEntity();
	}
}

Entity* ColliderComponent::GetEntity( const Collider* collider )
{
	if( collider == nullptr )
		return nullptr;

	const ColliderComponent* component = dynamic_cast<const ColliderComponent*>( collider->GetListener() );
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
	else if( m_PhysicsCollider->GetBody() == nullptr )
	{
		PlaceAtEntity();
	}
}

void ColliderComponent::AddToWorld()
{
	m_PhysicsCollider->SetListener( this );
	UpdateSettings();
	GetOwner()->GetLevel()->GetPhysicsWorld().AddCollider( m_PhysicsCollider.get() );
}

void ColliderComponent::UpdateShape()
{
	// Note: Before the component is on an entity, OnAddComponent does it instead
	if( !HasOwner() )
		return;

	// Note: The new one gets its body back with the event
	if( m_PhysicsCollider->GetType() != m_Type )
	{
		GetOwner()->GetLevel()->GetPhysicsWorld().RemoveCollider( m_PhysicsCollider.get() );
		m_PhysicsCollider = MakeCollider( m_Type );
		AddToWorld();
	}

	UpdateSizes();
	PlaceAtEntity();
	GetOwner()->Trigger( ColliderChanged{ this } );
}

void ColliderComponent::UpdateSizes()
{
	const Vec3  entityScale = GetOwner()->GetScale();
	const Vec3  scale       = Max( entityScale, -entityScale );
	const float acrossScale = Max( scale.x, scale.z );

	m_PhysicsCollider->SetOffset( m_Center * entityScale );
	switch( m_Type )
	{
	case ColliderType::Sphere:
		static_cast<SphereCollider&>( *m_PhysicsCollider ).SetRadius( Max( m_Radius * Max( acrossScale, scale.y ), kMinSize ) );
		break;
	case ColliderType::Box:
		static_cast<BoxCollider&>( *m_PhysicsCollider ).SetHalfSize( Max( m_Size * scale * Scalar( 0.5f ), Vec3( kMinSize, kMinSize, kMinSize ) ) );
		break;
	case ColliderType::Capsule: {
		const float radius = Max( m_Radius * acrossScale, kMinSize );
		static_cast<CapsuleCollider&>( *m_PhysicsCollider ).SetSize( radius, Max( m_Height * scale.y * 0.5f - radius, 0.0f ) );
		break;
	}
	case ColliderType::Mesh:
		UpdateMesh();
		break;
	case ColliderType::Hull:
		UpdateHull();
		break;
	case ColliderType::Cylinder:
		static_cast<CylinderCollider&>( *m_PhysicsCollider ).SetSize( Max( m_Radius * acrossScale, kMinSize ), Max( m_Height * scale.y * 0.5f, kMinSize ) );
		break;
	case ColliderType::Triangle:
		break;
	}
}

void ColliderComponent::UpdateMesh()
{
	if( !m_Model.Resolve( App::GetSession().GetResourceManager() ) )
	{
		GAIA_ERROR( "ColliderComponent: failed to load {}", m_Model.GetName() );
	}

	shared<const CollisionMesh> mesh;
	if( m_Model.Get() != nullptr )
	{
		const TriangleBvh& triangles = m_Model.Get()->GetTriangles();
		mesh                         = new_shared<CollisionMesh>( triangles.GetPositions(), triangles.GetIndices(), GetOwner()->GetScale() );
	}
	static_cast<MeshCollider&>( *m_PhysicsCollider ).SetMesh( mesh );
}

void ColliderComponent::UpdateHull()
{
	if( !m_Collider.Resolve( App::GetSession().GetResourceManager() ) )
	{
		GAIA_ERROR( "ColliderComponent: failed to load {}", m_Collider.GetName() );
	}

	shared<const CollisionHull> hull;
	if( m_Collider.Get() != nullptr && !m_Collider.Get()->GetPieces().empty() )
	{
		// Todo: A collider made of several, for the ones with more pieces
		const std::vector<ColliderPiece>& pieces = m_Collider.Get()->GetPieces();
		if( pieces.size() > 1 )
		{
			GAIA_ERROR( "ColliderComponent: {} has {} pieces, and only the first one is used", m_Collider.GetName(), pieces.size() );
		}

		hull = new_shared<CollisionHull>( pieces[0].hull, GetOwner()->GetScale() );
	}
	static_cast<HullCollider&>( *m_PhysicsCollider ).SetHull( hull );
}

void ColliderComponent::UpdateSettings()
{
	m_PhysicsCollider->SetFriction( m_Friction );
	m_PhysicsCollider->SetRestitution( m_Restitution );
	m_PhysicsCollider->SetCollisionFlags( m_CollisionFlags );
}

void ColliderComponent::PlaceAtEntity()
{
	RigidTransform pose( GetOwner()->GetTransform() );
	pose.rotation = NormalizeSafe( pose.rotation );
	m_PhysicsCollider->SetPose( pose );
	GetOwner()->GetLevel()->GetPhysicsWorld().UpdateCollider( m_PhysicsCollider.get() );
}
