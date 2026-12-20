#include "physicsComponent.h"

#include <core/app.h>
#include <core/log.h>
#include <gfx/model.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/quaternionTransforms.h>
#include <math/scaledTransform.h>
#include <math/vectorTransforms.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/colliderAsset.h>
#include <physics/shapes/collisionHull.h>
#include <physics/shapes/collisionMesh.h>
#include <scene/level.h>

#include <math.h>
#include <optional>
#include <string>
#include <vector>

RTTI_DEFINE_COMP( PhysicsComponent,
                  RTTI_PROPERTY( m_BodyType ),
                  RTTI_PROPERTY( m_ColliderType ),
                  RTTI_PROPERTY( m_LocalPose ),
                  RTTI_PROPERTY( m_Size ),
                  RTTI_PROPERTY( m_Radius ),
                  RTTI_PROPERTY( m_Height ),
                  RTTI_PROPERTY( m_Model ),
                  RTTI_PROPERTY( m_Collider ),
                  RTTI_PROPERTY( m_Friction ),
                  RTTI_PROPERTY( m_Restitution ),
                  RTTI_PROPERTY( m_RollingFriction ),
                  RTTI_PROPERTY( m_CollisionFlags ),
                  RTTI_PROPERTY( m_Mass ),
                  RTTI_PROPERTY( m_InitialLinearVelocity ),
                  RTTI_PROPERTY( m_InitialAngularVelocity ),
                  RTTI_PROPERTY( m_bLockedX ),
                  RTTI_PROPERTY( m_bLockedY ),
                  RTTI_PROPERTY( m_bLockedZ ),
                  RTTI_PROPERTY( m_bCanSleep ) )

void PhysicsComponent::OnAddComponent()
{
	Subscribe( GetOwner(), &PhysicsComponent::OnTransformChanged );

	PhysicsActor* actor = GetWorld().CreateActor();
	actor->SetEntity( GetOwner() );
	GetOwner()->SetActor( actor );
	UpdateBodySettings();
	UpdateActorPoseFromEntity();
	UpdateShape();
}

void PhysicsComponent::OnRemoveComponent()
{
	// Note: Before it is destroyed, for the entity to take its skeleton back
	PhysicsActor* actor = GetActor();
	GetOwner()->SetActor( nullptr );
	GetWorld().DestroyActor( actor );
}

void PhysicsComponent::Editor_OnPropertyChanged( std::string_view propertyName )
{
	UpdateBodySettings();
	UpdateShape();
}

void PhysicsComponent::Editor_DrawInspector()
{
	int type = static_cast<int>( GetBodyType() );
	if( Inspector::EditOption( "Type", type, { "Static", "Kinematic", "Dynamic" } ) )
	{
		SetBodyType( static_cast<BodyType>( type ) );
	}

	Editor_DrawShapeInspector();
	Editor_DrawSurfaceInspector();
	Editor_DrawBodyInspector();
}

void PhysicsComponent::Editor_SetSphere( float radius )
{
	m_ColliderType = ColliderType::Sphere;
	m_Radius       = radius;
	UpdateShape();
}

void PhysicsComponent::Editor_SetBox( const Vec3& size )
{
	m_ColliderType = ColliderType::Box;
	m_Size         = size;
	UpdateShape();
}

void PhysicsComponent::Editor_SetCapsule( float radius, float height )
{
	m_ColliderType = ColliderType::Capsule;
	m_Radius       = radius;
	m_Height       = height;
	UpdateShape();
}

void PhysicsComponent::Editor_SetCylinder( float radius, float height )
{
	m_ColliderType = ColliderType::Cylinder;
	m_Radius       = radius;
	m_Height       = height;
	UpdateShape();
}

void PhysicsComponent::Editor_SetMesh( std::string_view modelName )
{
	m_ColliderType = ColliderType::Mesh;
	m_Model.SetName( modelName );
	UpdateShape();
}

void PhysicsComponent::Editor_SetCompound( std::string_view colliderName )
{
	m_ColliderType = ColliderType::Compound;
	m_Collider.SetName( colliderName );
	UpdateShape();
}

const ColliderData* PhysicsComponent::GetColliderData() const
{
	return GetColliderType() == ColliderType::Compound && m_Collider.Get() != nullptr ? &m_Collider.Get()->GetData() : nullptr;
}

void PhysicsComponent::SetLocalPose( const RigidTransform& pose )
{
	m_LocalPose = pose;
	UpdateShape();
}

void PhysicsComponent::SetCollisionFlags( const CollisionFlags& flags )
{
	m_CollisionFlags = flags;
	UpdateColliderSettings();
}

void PhysicsComponent::SetFriction( float friction )
{
	m_Friction = friction;
	UpdateColliderSettings();
}

void PhysicsComponent::SetRestitution( float restitution )
{
	m_Restitution = restitution;
	UpdateColliderSettings();
}

void PhysicsComponent::SetRollingFriction( float friction )
{
	m_RollingFriction = friction;
	UpdateColliderSettings();
}

void PhysicsComponent::SetBodyType( BodyType type )
{
	m_BodyType = type;
	UpdateBodySettings();
}

void PhysicsComponent::SetLockedRotation( bool bX, bool bY, bool bZ )
{
	m_bLockedX = bX;
	m_bLockedY = bY;
	m_bLockedZ = bZ;
	UpdateBodySettings();
}

void PhysicsComponent::SetCanSleep( bool bCanSleep )
{
	m_bCanSleep = bCanSleep;
	UpdateBodySettings();
}

void PhysicsComponent::SetMass( float mass )
{
	m_Mass = mass;
	UpdateBodySettings();
}

void PhysicsComponent::SetInitialLinearVelocity( const Vec3& velocity )
{
	m_InitialLinearVelocity = velocity;
	UpdateBodySettings();
}

void PhysicsComponent::SetInitialAngularVelocity( const Vec3& velocity )
{
	m_InitialAngularVelocity = velocity;
	UpdateBodySettings();
}

void PhysicsComponent::OnTransformChanged( const TransformChanged& event )
{
	if( event.prevTransform.scale != event.newTransform.scale )
	{
		UpdateShape();
	}
}

void PhysicsComponent::Editor_DrawShapeInspector()
{
	if( GetActor()->GetBodyCount() > 1 )
	{
		const std::string note = std::to_string( GetActor()->GetBodyCount() ) + " bodies and " + std::to_string( GetActor()->GetJointCount() ) + " joints, from its collider";
		Inspector::ShowNote( note.c_str() );
	}

	int  type      = static_cast<int>( GetColliderType() );
	bool bChanged  = Inspector::EditOption( "Shape", type, { "Sphere", "Box", "Capsule", "Mesh", "Compound", "Cylinder" } );
	m_ColliderType = static_cast<ColliderType>( type );

	constexpr float kSpeed = 0.01f;
	bChanged |= Inspector::EditVec3( "Center", m_LocalPose.position, kSpeed );
	bChanged |= Inspector::EditRotation( "Rotation", m_LocalPose.rotation, m_Editor_ShownAngles );
	if( GetColliderType() == ColliderType::Box )
	{
		bChanged |= Inspector::EditVec3( "Size", m_Size, kSpeed );
	}
	else if( GetColliderType() == ColliderType::Mesh )
	{
		std::string modelName = m_Model.GetName();
		if( Inspector::EditResource( "Model", GetTypeId<Model>(), modelName ) )
		{
			m_Model.SetName( modelName );
			bChanged = true;
		}
	}
	else if( GetColliderType() == ColliderType::Compound )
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

	if( GetColliderType() == ColliderType::Capsule || GetColliderType() == ColliderType::Cylinder )
	{
		bChanged |= Inspector::EditFloat( "Height", m_Height, kSpeed );
	}

	if( bChanged )
	{
		UpdateShape();
	}
}

void PhysicsComponent::Editor_DrawSurfaceInspector()
{
	// Note: Some shape can resolve with its own flags
	u32 resolved = 0;
	for( u32 i = 0; i < GetActor()->GetColliderCount(); ++i )
	{
		resolved |= GetActor()->GetCollider( i ).GetCollisionFlags().resolve;
	}
	if( resolved != 0 )
	{
		Inspector::EditSlider( "Friction", m_Friction, 0.0f, 1.0f );
		Inspector::EditSlider( "Restitution", m_Restitution, 0.0f, 1.0f );
		Inspector::EditSlider( "RollingFriction", m_RollingFriction, 0.0f, 0.1f, "%.3f m" );
	}

	Inspector::EditCollisionFlags( m_CollisionFlags );
	UpdateColliderSettings();
}

void PhysicsComponent::Editor_DrawBodyInspector()
{
	if( GetBodyType() == BodyType::Dynamic && Inspector::EditFloat( "Mass", m_Mass ) )
	{
		SetMass( m_Mass );
	}

	if( GetBodyType() == BodyType::Dynamic && Inspector::EditAxes( "LockRotation", m_bLockedX, m_bLockedY, m_bLockedZ ) )
	{
		UpdateBodySettings();
	}

	if( GetBodyType() == BodyType::Static )
		return;

	if( Inspector::EditBool( "CanSleep", m_bCanSleep ) )
	{
		UpdateBodySettings();
	}

	// Note: The ones it starts with, and once it is simulated the ones it has
	const bool bSimulated      = GetActor()->GetBody().HasSimulated();
	Vec3       linearVelocity  = bSimulated ? GetActor()->GetBody().GetLinearVelocity() : m_InitialLinearVelocity;
	Vec3       angularVelocity = bSimulated ? GetActor()->GetBody().GetAngularVelocity() : m_InitialAngularVelocity;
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
		GetActor()->SetVelocity( linearVelocity, angularVelocity );
		return;
	}
	m_InitialLinearVelocity  = linearVelocity;
	m_InitialAngularVelocity = angularVelocity;
	UpdateBodySettings();
}

PhysicsActor* PhysicsComponent::GetActor() const
{
	return HasOwner() ? GetOwner()->GetActor() : nullptr;
}

PhysicsWorld& PhysicsComponent::GetWorld() const
{
	return GetOwner()->GetLevel()->GetPhysicsWorld();
}

void PhysicsComponent::UpdateShape()
{
	// Note: Before the component is on an entity, OnAddComponent does it instead
	if( GetActor() == nullptr )
		return;

	if( GetColliderType() == ColliderType::Compound && !m_Collider.Resolve( App::GetSession().GetResourceManager() ) )
	{
		GAIA_ERROR( "PhysicsComponent: failed to load {}", m_Collider.GetName() );
	}

	MakeColliders();
	UpdateSizes();
	UpdateColliderSettings();
	UpdateLocalPose();
	GetActor()->UpdateShape();
	AddJoints();
	SetActorBones();
}

void PhysicsComponent::MakeColliders()
{
	const ColliderData* data  = GetColliderData();
	const u64           count = data != nullptr && !data->IsEmpty() ? data->bodies.size() : 1;
	if( GetActor()->GetColliderCount() == count && GetActor()->GetCollider().GetType() == GetColliderType() )
		return;

	std::vector<unique<Collider>> colliders;
	for( u64 i = 0; i < count; ++i )
	{
		colliders.push_back( MakeCollider( GetColliderType() ) );
	}
	GetActor()->SetColliders( std::move( colliders ) );
}

void PhysicsComponent::UpdateSizes()
{
	const Vec3 entityScale = GetOwner()->GetScale();
	const Vec3 scale       = Max( entityScale, -entityScale );
	if( GetColliderType() == ColliderType::Mesh )
	{
		UpdateMesh();
	}
	else if( GetColliderType() == ColliderType::Compound )
	{
		UpdateCompound();
	}
	else
	{
		GetActor()->GetCollider().SetShapeSize( { m_Size, m_Radius, m_Height }, scale );
	}
}

void PhysicsComponent::UpdateMesh()
{
	if( !m_Model.Resolve( App::GetSession().GetResourceManager() ) )
	{
		GAIA_ERROR( "PhysicsComponent: failed to load {}", m_Model.GetName() );
	}

	shared<const CollisionMesh> mesh;
	if( m_Model.Get() != nullptr )
	{
		const TriangleBvh& triangles = m_Model.Get()->GetTriangles();
		mesh                         = new_shared<CollisionMesh>( triangles.GetPositions(), triangles.GetIndices(), GetOwner()->GetScale() );
	}
	static_cast<MeshCollider&>( GetActor()->GetCollider() ).SetMesh( mesh );
}

void PhysicsComponent::UpdateCompound()
{
	const ColliderData* data = GetColliderData();
	for( u32 i = 0; i < GetActor()->GetColliderCount(); ++i )
	{
		CompoundCollider& compound = static_cast<CompoundCollider&>( GetActor()->GetCollider( i ) );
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
}

void PhysicsComponent::AddJoints()
{
	if( GetActor()->GetBodyCount() == 1 )
		return;

	for( ColliderJoint joint : GetColliderData()->joints )
	{
		joint.Editor_Transform( MakeScale( GetOwner()->GetScale() ) );
		GetActor()->AddJoint( MakeJoint( joint, &GetActor()->GetBody( joint.first ), &GetActor()->GetBody( joint.second ), GetActor()->GetBody().GetPose() ) );
	}
	GetActor()->IgnoreOverlaps();
}

void PhysicsComponent::UpdateLocalPose()
{
	const RigidTransform localPose( GetLocalPose().position * GetOwner()->GetScale(), NormalizeSafe( GetLocalPose().rotation ) );
	if( localPose == GetActor()->GetLocalPose() )
		return;

	GetActor()->SetLocalPose( localPose );

	// Note: Again from the entity, so many small changes don't add up their rounding
	UpdateActorPoseFromEntity();
}

void PhysicsComponent::UpdateColliderSettings()
{
	if( GetActor() == nullptr )
		return;

	const ColliderData* data = GetColliderData();
	for( u32 i = 0; i < GetActor()->GetColliderCount(); ++i )
	{
		Collider& collider = GetActor()->GetCollider( i );
		collider.SetFriction( m_Friction );
		collider.SetRestitution( m_Restitution );
		collider.SetRollingFriction( m_RollingFriction );
		collider.SetCollisionFlags( GetCollisionFlags() );
		if( data == nullptr )
			continue;

		for( u32 shape = 0; shape < collider.GetShapeCount(); ++shape )
		{
			const std::optional<CollisionFlags>& flags = data->bodies[i].shapes[shape].flags;
			if( flags.has_value() )
			{
				collider.SetShapeFlags( shape, *flags );
			}
		}
	}
	GetActor()->WakeAround();
}

void PhysicsComponent::UpdateBodySettings()
{
	if( GetActor() == nullptr )
		return;

	GetActor()->SetBodyType( GetBodyType() );
	GetActor()->SetLockedRotation( m_bLockedX, m_bLockedY, m_bLockedZ );
	GetActor()->SetCanSleep( m_bCanSleep );
	GetActor()->SetMass( m_Mass );
	GetActor()->SetInitialVelocity( m_InitialLinearVelocity, m_InitialAngularVelocity );
}

void PhysicsComponent::UpdateActorPoseFromEntity()
{
	GetActor()->SetInterpolatedPose( RigidTransform( GetOwner()->GetTransform() ) );
}

void PhysicsComponent::SetActorBones()
{
	std::vector<u32> bones;
	if( GetActor()->GetBodyCount() > 1 )
	{
		for( const ColliderBody& body : GetColliderData()->bodies )
		{
			bones.push_back( body.bone );
		}
	}
	GetActor()->SetBones( bones, GetOwner()->GetScale() );
	GetOwner()->AssignSkeleton();
}
