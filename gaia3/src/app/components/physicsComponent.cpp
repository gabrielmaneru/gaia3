#include "physicsComponent.h"

#include <app/app.h>
#include <app/components/modelComponent.h>
#include <app/scene/level.h>
#include <core/gfx/model.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/scaledTransform.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/collider/collider.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/colliderAsset.h>
#include <core/physics/shapes/collisionHull.h>
#include <core/physics/shapes/collisionMesh.h>
#include <core/system/log.h>

#include <math.h>
#include <string>
#include <utility>
#include <vector>

RTTI_DEFINE_COMP( PhysicsComponent,
                  RTTI_PROPERTY( m_BodyType ),
                  RTTI_PROPERTY( m_ColliderType ),
                  RTTI_PROPERTY( m_LocalPose ),
                  RTTI_PROPERTY( m_Size ),
                  RTTI_PROPERTY( m_Radius ),
                  RTTI_PROPERTY( m_Height ),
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
                  RTTI_PROPERTY( m_bCanSleep ),
                  RTTI_PROPERTY( m_bSelfCollides ) )

void PhysicsComponent::OnAddComponent()
{
	Subscribe( GetOwner(), &PhysicsComponent::OnTransformChanged );
	Subscribe( GetOwner(), &PhysicsComponent::OnModelChanged );

	PhysicsActor* actor = GetWorld().CreateActor();
	actor->SetEntity( GetOwner() );
	GetOwner()->SetActor( actor );
	UpdateBodySettings();
	UpdateActorPoseFromEntity();
	UpdateShape();
}

void PhysicsComponent::OnRemoveComponent()
{
	// Note: Done before the actor is destroyed, so the entity can take its skeleton back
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

void PhysicsComponent::Editor_SetMesh()
{
	m_ColliderType = ColliderType::Mesh;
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

void PhysicsComponent::SetSelfCollides( bool bSelfCollides )
{
	m_bSelfCollides = bSelfCollides;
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

void PhysicsComponent::OnModelChanged( const ModelChanged& event )
{
	if( GetColliderType() == ColliderType::Mesh )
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
		const ModelComponent* modelComponent = GetOwner()->GetComponent<ModelComponent>();
		if( modelComponent == nullptr || modelComponent->GetModel() == nullptr )
		{
			Inspector::ShowNote( "Has the triangles of a ModelComponent on this entity, add one with a model" );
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
	// Note: Includes the flags of each shape, so these are shown when any shape can push others apart
	bool bChanged = false;
	if( GetActor()->GetCollider().GetCollisionFlags().resolve != 0 )
	{
		bChanged |= Inspector::EditSlider( "Friction", m_Friction, 0.0f, 1.0f );
		bChanged |= Inspector::EditSlider( "Restitution", m_Restitution, 0.0f, 1.0f );
		bChanged |= Inspector::EditSlider( "RollingFriction", m_RollingFriction, 0.0f, 0.1f, "%.3f m" );
	}

	bChanged |= Inspector::EditCollisionFlags( m_CollisionFlags );
	if( bChanged )
	{
		UpdateColliderSettings();
	}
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

	if( GetActor()->GetBodyCount() > 1 && Inspector::EditBool( "SelfCollides", m_bSelfCollides ) )
	{
		UpdateBodySettings();
	}

	// Note: Before the first step it shows the initial velocities, and after it the current ones
	const bool bSimulated      = GetActor()->HasSimulated();
	Vec3       linearVelocity  = bSimulated ? GetActor()->GetLinearVelocity() : m_InitialLinearVelocity;
	Vec3       angularVelocity = bSimulated ? GetActor()->GetAngularVelocity() : m_InitialAngularVelocity;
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
	// Note: Without an entity yet, OnAddComponent does it later
	if( GetActor() == nullptr )
		return;

	if( GetColliderType() == ColliderType::Compound && !App::GetSession().GetResourceManager().Resolve( m_Collider ) )
	{
		GAIA_ERROR( "PhysicsComponent: failed to load {}", m_Collider.GetName() );
	}

	UpdateLocalPose();
	std::vector<u32> bodies;
	unique<Collider> collider = MakeActorCollider( bodies );
	GetActor()->SetCollider( std::move( collider ), bodies );
	UpdateColliderSettings();
	AddJoints();
	SetActorBones();
}

unique<Collider> PhysicsComponent::MakeActorCollider( std::vector<u32>& outBodies )
{
	unique<Collider> collider;
	if( GetColliderType() == ColliderType::Mesh )
	{
		collider = MakeMesh();
	}
	else if( GetColliderData() != nullptr )
	{
		collider = MakeCollider( *GetColliderData(), GetOwner()->GetScale(), outBodies );
	}
	else
	{
		const Vec3 scale = GetOwner()->GetScale();
		collider         = MakeCollider( GetColliderType() );
		collider->SetShapeSize( { m_Size, m_Radius, m_Height }, Max( scale, -scale ) );
	}
	return collider;
}

unique<Collider> PhysicsComponent::MakeMesh()
{
	const ModelComponent*       modelComponent = GetOwner()->GetComponent<ModelComponent>();
	const Model*                model          = modelComponent != nullptr ? modelComponent->GetModel() : nullptr;
	shared<const CollisionMesh> mesh;
	if( model != nullptr )
	{
		const TriangleBvh& triangles = model->GetTriangles();
		mesh                         = new_shared<CollisionMesh>( triangles.GetPositions(), triangles.GetIndices(), GetOwner()->GetScale() );
	}
	unique<MeshCollider> collider = new_unique<MeshCollider>();
	collider->SetMesh( mesh );
	return collider;
}

void PhysicsComponent::AddJoints()
{
	if( GetActor()->GetBodyCount() == 1 )
		return;

	for( ColliderJoint joint : GetColliderData()->joints )
	{
		joint.Editor_Transform( MakeScale( GetOwner()->GetScale() ) );
		GetActor()->AddJoint( MakeJoint( joint, GetActor(), joint.first, GetActor(), joint.second, GetActor()->GetLocalPose() ) );
	}
	GetActor()->IgnoreOverlaps();
}

void PhysicsComponent::UpdateLocalPose()
{
	const RigidTransform localPose( GetLocalPose().position * GetOwner()->GetScale(), NormalizeSafe( GetLocalPose().rotation ) );
	if( localPose == GetActor()->GetLocalPose() )
		return;

	GetActor()->SetLocalPose( localPose );

	// Note: Starts again from the entity, so that many small changes don't add up rounding errors
	UpdateActorPoseFromEntity();
}

void PhysicsComponent::UpdateColliderSettings()
{
	if( GetActor() == nullptr )
		return;

	GetActor()->SetFriction( m_Friction );
	GetActor()->SetRestitution( m_Restitution );
	GetActor()->SetRollingFriction( m_RollingFriction );
	GetActor()->SetCollisionFlags( GetCollisionFlags() );
	if( GetColliderData() == nullptr )
		return;

	const std::vector<const ColliderShape*> shapes = GetColliderData()->GetShapes();
	for( u32 i = 0; i < shapes.size(); ++i )
	{
		if( shapes[i]->flags.has_value() )
		{
			GetActor()->SetShapeFlags( i, *shapes[i]->flags );
		}
	}
}

void PhysicsComponent::UpdateBodySettings()
{
	if( GetActor() == nullptr )
		return;

	GetActor()->SetBodyType( GetBodyType() );
	GetActor()->SetLockedRotation( m_bLockedX, m_bLockedY, m_bLockedZ );
	GetActor()->SetCanSleep( m_bCanSleep );
	GetActor()->SetSelfCollides( m_bSelfCollides );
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
