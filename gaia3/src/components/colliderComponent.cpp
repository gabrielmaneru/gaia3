#include "colliderComponent.h"

#include <core/app.h>
#include <core/log.h>
#include <editor/inspector.h>
#include <gfx/model.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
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
	if( m_PhysicsCollider->GetCollisionFlags().resolve != 0 )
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
	case ColliderType::Compound:
		UpdateCompound();
		break;
	case ColliderType::Cylinder:
		static_cast<CylinderCollider&>( *m_PhysicsCollider ).SetSize( Max( m_Radius * acrossScale, kMinSize ), Max( m_Height * scale.y * 0.5f, kMinSize ) );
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
	static_cast<MeshCollider&>( *m_PhysicsCollider ).SetMesh( mesh );
}

void ColliderComponent::UpdateCompound()
{
	if( !m_Collider.Resolve( App::GetSession().GetResourceManager() ) )
	{
		GAIA_ERROR( "ColliderComponent: failed to load {}", m_Collider.GetName() );
	}

	CompoundCollider& compound = static_cast<CompoundCollider&>( *m_PhysicsCollider );
	while( compound.GetShapeCount() > 0 )
	{
		compound.RemoveShape( compound.GetShapeCount() - 1 );
	}
	if( m_Collider.Get() != nullptr )
	{
		// Todo: A collider for each body. For now they are all as one
		for( const ColliderShape* shape : m_Collider.Get()->GetData().GetShapes() )
		{
			RigidTransform   pose;
			unique<Collider> collider = MakeCollider( *shape, GetOwner()->GetScale(), pose );
			compound.AddShape( std::move( collider ), pose, shape->density );
		}
	}
	UpdateSettings();
}

void ColliderComponent::UpdateSettings()
{
	m_PhysicsCollider->SetFriction( m_Friction );
	m_PhysicsCollider->SetRestitution( m_Restitution );
	m_PhysicsCollider->SetRollingFriction( m_RollingFriction );
	m_PhysicsCollider->SetCollisionFlags( m_CollisionFlags );
	if( m_PhysicsCollider->GetType() != ColliderType::Compound || m_Collider.Get() == nullptr )
		return;

	CompoundCollider&                       compound = static_cast<CompoundCollider&>( *m_PhysicsCollider );
	const std::vector<const ColliderShape*> shapes   = m_Collider.Get()->GetData().GetShapes();
	for( u32 i = 0; i < compound.GetShapeCount(); ++i )
	{
		if( shapes[i]->flags.has_value() )
		{
			compound.SetShapeFlags( i, *shapes[i]->flags );
		}
	}
}

void ColliderComponent::PlaceAtEntity()
{
	RigidTransform pose( GetOwner()->GetTransform() );
	pose.rotation = NormalizeSafe( pose.rotation );
	m_PhysicsCollider->SetPose( pose * GetScaledLocalPose() );
	GetOwner()->GetLevel()->GetPhysicsWorld().UpdateCollider( m_PhysicsCollider.get() );
}
