#include "colliderComponent.h"

#include <core/app.h>
#include <core/log.h>
#include <editor/inspector.h>
#include <gfx/model.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/hullCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/colliderAsset.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>
#include <scene/level.h>

#include <math.h>
#include <optional>
#include <string>
#include <vector>

namespace
{
// Note: A collider of no size has no inertia
constexpr float kMinSize = 0.001f;

unique<Collider> MakeCollider( ColliderType type )
{
	switch( type )
	{
	case ColliderType::Sphere:
		return new_unique<SphereCollider>();
	case ColliderType::Box:
	case ColliderType::Hull:
	case ColliderType::Triangle:
		break;
	case ColliderType::Capsule:
		return new_unique<CapsuleCollider>();
	case ColliderType::Mesh:
		return new_unique<MeshCollider>();
	case ColliderType::Compound:
		return new_unique<CompoundCollider>();
	case ColliderType::Cylinder:
		return new_unique<CylinderCollider>();
	}
	return new_unique<BoxCollider>();
}
} // namespace

RTTI_DEFINE_COMP( ColliderComponent,
                  RTTI_PROPERTY( m_Type ),
                  RTTI_PROPERTY( m_LocalPose ),
                  RTTI_PROPERTY( m_Size ),
                  RTTI_PROPERTY( m_Radius ),
                  RTTI_PROPERTY( m_Height ),
                  RTTI_PROPERTY( m_Model ),
                  RTTI_PROPERTY( m_Collider ),
                  RTTI_PROPERTY( m_Friction ),
                  RTTI_PROPERTY( m_Restitution ),
                  RTTI_PROPERTY( m_RollingFriction ),
                  RTTI_PROPERTY( m_CollisionFlags ) )

ColliderComponent::ColliderComponent()
{
	m_PhysicsColliders.push_back( MakeCollider( m_Type ) );
}

void ColliderComponent::OnAddComponent()
{
	Subscribe( GetOwner(), &ColliderComponent::OnTransformChanged );
	AddToWorld();
	UpdateShape();
}

void ColliderComponent::OnRemoveComponent()
{
	RemoveFromWorld();
	for( const unique<Collider>& collider : m_PhysicsColliders )
	{
		collider->SetBody( nullptr );
	}
	GetOwner()->Trigger( ColliderChanged() );
}

void ColliderComponent::OnPropertyChanged( std::string_view propertyName )
{
	UpdateShape();
	UpdateSettings();
}

void ColliderComponent::DrawInspector()
{
	int  type     = static_cast<int>( m_Type );
	bool bChanged = Inspector::EditOption( "Type", type, { "Sphere", "Box", "Capsule", "Mesh", "Compound", "Cylinder" } );
	m_Type        = static_cast<ColliderType>( type );

	constexpr float kSpeed = 0.01f;
	bChanged |= Inspector::EditVec3( "Center", m_LocalPose.position, kSpeed );
	bChanged |= Inspector::EditRotation( "Rotation", m_LocalPose.rotation, m_ShownAngles );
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
	else if( m_Type == ColliderType::Compound )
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

	// Note: Some shape can resolve with its own flags
	u32 resolved = 0;
	for( const unique<Collider>& collider : m_PhysicsColliders )
	{
		resolved |= collider->GetCollisionFlags().resolve;
	}
	if( resolved != 0 )
	{
		Inspector::EditSlider( "Friction", m_Friction, 0.0f, 1.0f );
		Inspector::EditSlider( "Restitution", m_Restitution, 0.0f, 1.0f );
		Inspector::EditSlider( "RollingFriction", m_RollingFriction, 0.0f, 0.1f, "%.3f m" );
	}

	Inspector::EditCollisionFlags( m_CollisionFlags );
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

void ColliderComponent::SetCompound( std::string_view colliderName )
{
	m_Type = ColliderType::Compound;
	m_Collider.SetName( colliderName );
	UpdateShape();
}

void ColliderComponent::SetLocalPose( const RigidTransform& pose )
{
	m_LocalPose = pose;
	UpdateShape();
}

RigidTransform ColliderComponent::GetScaledLocalPose() const
{
	return RigidTransform( m_LocalPose.position * GetOwner()->GetScale(), NormalizeSafe( m_LocalPose.rotation ) );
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

void ColliderComponent::SetRollingFriction( float friction )
{
	m_RollingFriction = friction;
	UpdateSettings();
}

Entity* ColliderComponent::GetEntity( const Collider* collider )
{
	if( collider == nullptr )
		return nullptr;

	const ColliderComponent* component = dynamic_cast<const ColliderComponent*>( collider->GetListener() );
	return component != nullptr ? component->GetOwner() : nullptr;
}

u32 ColliderComponent::GetBodyIndex( const Collider* collider )
{
	const ColliderComponent* component = collider != nullptr ? dynamic_cast<const ColliderComponent*>( collider->GetListener() ) : nullptr;
	if( component == nullptr )
		return 0;

	for( u32 i = 0; i < component->GetColliderCount(); ++i )
	{
		if( &component->GetCollider( i ) == collider )
			return i;
	}
	return 0;
}

const ColliderData* ColliderComponent::GetColliderData() const
{
	return m_Type == ColliderType::Compound && m_Collider.Get() != nullptr ? &m_Collider.Get()->GetData() : nullptr;
}

void ColliderComponent::OnCollisionStarted( Collider& collider, Collider& other )
{
	// Note: Its own bodies can touch each other
	const Entity* entity = GetEntity( &other );
	if( entity != nullptr && entity != GetOwner() )
	{
		GetOwner()->QueueEvent( CollisionStarted{ entity->GetId(), GetBodyIndex( &collider ), GetBodyIndex( &other ) } );
	}
}

void ColliderComponent::OnCollisionEnded( Collider& collider, Collider& other )
{
	const Entity* entity = GetEntity( &other );
	if( entity != nullptr && entity != GetOwner() )
	{
		GetOwner()->QueueEvent( CollisionEnded{ entity->GetId(), GetBodyIndex( &collider ), GetBodyIndex( &other ) } );
	}
}

void ColliderComponent::OnTransformChanged( const TransformChanged& event )
{
	if( event.prevTransform.scale != event.newTransform.scale )
	{
		UpdateShape();
	}
	else if( GetCollider().GetBody() == nullptr )
	{
		PlaceAtEntity();
	}
}

void ColliderComponent::AddToWorld()
{
	UpdateSettings();
	for( const unique<Collider>& collider : m_PhysicsColliders )
	{
		collider->SetListener( this );
		GetOwner()->GetLevel()->GetPhysicsWorld().AddCollider( collider.get() );
	}
}

void ColliderComponent::RemoveFromWorld()
{
	for( const unique<Collider>& collider : m_PhysicsColliders )
	{
		GetOwner()->GetLevel()->GetPhysicsWorld().RemoveCollider( collider.get() );
	}
}

void ColliderComponent::MakeColliders()
{
	const ColliderData* data  = GetColliderData();
	const u64           count = data != nullptr && !data->IsEmpty() ? data->bodies.size() : 1;
	if( GetCollider().GetType() == m_Type && m_PhysicsColliders.size() == count )
		return;

	// Note: The new ones get their bodies back with the event
	RemoveFromWorld();
	m_PhysicsColliders.clear();
	for( u64 i = 0; i < count; ++i )
	{
		m_PhysicsColliders.push_back( MakeCollider( m_Type ) );
	}
	AddToWorld();
}

void ColliderComponent::UpdateShape()
{
	// Note: Before the component is on an entity, OnAddComponent does it instead
	if( !HasOwner() )
		return;

	if( m_Type == ColliderType::Compound && !m_Collider.Resolve( App::GetSession().GetResourceManager() ) )
	{
		GAIA_ERROR( "ColliderComponent: failed to load {}", m_Collider.GetName() );
	}

	MakeColliders();
	UpdateSizes();
	PlaceAtEntity();
	GetOwner()->Trigger( ColliderChanged{ this } );
}

void ColliderComponent::UpdateSizes()
{
	const Vec3  entityScale = GetOwner()->GetScale();
	const Vec3  scale       = Max( entityScale, -entityScale );
	const float acrossScale = Max( scale.x, scale.z );
	Collider&   collider    = *m_PhysicsColliders.front();

	switch( m_Type )
	{
	case ColliderType::Sphere:
		static_cast<SphereCollider&>( collider ).SetRadius( Max( m_Radius * Max( acrossScale, scale.y ), kMinSize ) );
		break;
	case ColliderType::Box:
		static_cast<BoxCollider&>( collider ).SetHalfSize( Max( m_Size * scale * Scalar( 0.5f ), Vec3( kMinSize, kMinSize, kMinSize ) ) );
		break;
	case ColliderType::Capsule: {
		const float radius = Max( m_Radius * acrossScale, kMinSize );
		static_cast<CapsuleCollider&>( collider ).SetSize( radius, Max( m_Height * scale.y * 0.5f - radius, 0.0f ) );
		break;
	}
	case ColliderType::Mesh:
		UpdateMesh();
		break;
	case ColliderType::Compound:
		UpdateCompound();
		break;
	case ColliderType::Cylinder:
		static_cast<CylinderCollider&>( collider ).SetSize( Max( m_Radius * acrossScale, kMinSize ), Max( m_Height * scale.y * 0.5f, kMinSize ) );
		break;
	case ColliderType::Hull:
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
	static_cast<MeshCollider&>( *m_PhysicsColliders.front() ).SetMesh( mesh );
}

void ColliderComponent::UpdateCompound()
{
	const ColliderData* data = GetColliderData();
	for( u64 i = 0; i < m_PhysicsColliders.size(); ++i )
	{
		CompoundCollider& compound = static_cast<CompoundCollider&>( *m_PhysicsColliders[i] );
		while( compound.GetShapeCount() > 0 )
		{
			compound.RemoveShape( compound.GetShapeCount() - 1 );
		}
		if( data == nullptr || data->IsEmpty() )
			continue;

		for( const ColliderShape& shape : data->bodies[i].shapes )
		{
			RigidTransform   pose;
			unique<Collider> collider = MakeCollider( shape, GetOwner()->GetScale(), pose );
			compound.AddShape( std::move( collider ), pose, shape.density );
		}
	}
	UpdateSettings();
}

void ColliderComponent::UpdateSettings()
{
	const ColliderData* data = GetColliderData();
	for( u64 i = 0; i < m_PhysicsColliders.size(); ++i )
	{
		Collider& collider = *m_PhysicsColliders[i];
		collider.SetFriction( m_Friction );
		collider.SetRestitution( m_Restitution );
		collider.SetRollingFriction( m_RollingFriction );
		collider.SetCollisionFlags( m_CollisionFlags );
		if( collider.GetType() != ColliderType::Compound || data == nullptr )
			continue;

		CompoundCollider& compound = static_cast<CompoundCollider&>( collider );
		for( u32 shape = 0; shape < compound.GetShapeCount(); ++shape )
		{
			const std::optional<CollisionFlags>& flags = data->bodies[i].shapes[shape].flags;
			if( flags.has_value() )
			{
				compound.SetShapeFlags( shape, *flags );
			}
		}
	}

	if( !HasOwner() )
		return;

	for( const unique<Collider>& collider : m_PhysicsColliders )
	{
		GetOwner()->GetLevel()->GetPhysicsWorld().WakeAround( *collider );
	}
}

void ColliderComponent::PlaceAtEntity()
{
	RigidTransform pose( GetOwner()->GetTransform() );
	pose.rotation = NormalizeSafe( pose.rotation );
	for( const unique<Collider>& collider : m_PhysicsColliders )
	{
		collider->SetPose( pose * GetScaledLocalPose() );
		GetOwner()->GetLevel()->GetPhysicsWorld().UpdateCollider( collider.get() );
	}
}
