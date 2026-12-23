#pragma once

#include <app/editor/inspector.h>
#include <app/scene/componentFactory.h>
#include <core/math/rigidTransform.h>
#include <core/physics/collider/collider.h>
#include <core/physics/physicsActor.h>
#include <core/system/resourceRef.h>
#include <core/system/types.h>

#include <string_view>
#include <vector>

class ColliderAsset;
class PhysicsWorld;
struct ColliderData;
struct ModelChanged;
struct TransformChanged;

// Has the level's PhysicsWorld make an actor for its entity, with a shape that the entity's scale stretches. Static by default, like a
// wall. A .collider is always a single compound, with several bodies when it has them, and the joints between them. The entity goes with
// the first one, and the bones of its model with all of them
class PhysicsComponent : public Component
{
	RTTI_DECLARE_COMP( PhysicsComponent, Component )
public:
	void OnAddComponent() override;
	void OnRemoveComponent() override;

	void Editor_OnPropertyChanged( std::string_view propertyName ) override;
	void Editor_DrawInspector() override;

	// Note: What its shape is. A game only has the one it was saved with
	void Editor_SetSphere( float radius );
	void Editor_SetBox( const Vec3& size );

	// Note: height is the whole capsule's, round ends included
	void Editor_SetCapsule( float radius, float height );
	void Editor_SetCylinder( float radius, float height );

	// Note: The triangles of the entity's ModelComponent, as built. For something that never moves, like a floor or a level's walls
	void Editor_SetMesh();

	// Note: A .collider's bodies, from the Model Editor. Solid, so they can also move
	void Editor_SetCompound( std::string_view colliderName );

	ColliderType GetColliderType() const { return m_ColliderType; }

	// Note: Null unless it is a compound with its file
	const ColliderData* GetColliderData() const;

	// Note: Where the bodies are from the entity, which is their pivot. Before the entity's scale
	const RigidTransform& GetLocalPose() const { return m_LocalPose; }
	void                  SetLocalPose( const RigidTransform& pose );

	const CollisionFlags& GetCollisionFlags() const { return m_CollisionFlags; }
	void                  SetCollisionFlags( const CollisionFlags& flags );
	void                  SetFriction( float friction );
	void                  SetRestitution( float restitution );
	void                  SetRollingFriction( float friction );

	// Note: For every body
	BodyType GetBodyType() const { return m_BodyType; }
	void     SetBodyType( BodyType type );
	void     SetLockedRotation( bool bX, bool bY, bool bZ );
	void     SetCanSleep( bool bCanSleep );

	// Note: Whether its bodies push each other, when it has several
	void SetSelfCollides( bool bSelfCollides );

	// Note: The whole one, that each body has a share of by its volume and density
	void SetMass( float mass );

	// Note: The ones it has from the first step it takes, on top of any it was given before. They are saved with the level
	void SetInitialLinearVelocity( const Vec3& velocity );
	void SetInitialAngularVelocity( const Vec3& velocity );

protected:
	// Note: The entity's, null off one. Always the same, but when the shape or the entity's scale changes its other bodies and its joints
	// are made again at rest, known by their index in the .collider
	PhysicsActor* GetActor() const;

private:
	void OnTransformChanged( const TransformChanged& event );
	void OnModelChanged( const ModelChanged& event );

	void Editor_DrawShapeInspector();
	void Editor_DrawSurfaceInspector();
	void Editor_DrawBodyInspector();

	PhysicsWorld& GetWorld() const;

	// Note: Everything that the type, the sizes, the local pose or the entity's scale change
	void UpdateShape();

	// Note: With the entity's scale and its settings, and the number of the body of each shape. A sphere, a capsule and a cylinder stay
	// round, growing with the largest one across
	unique<Collider> MakeActorCollider( std::vector<u32>& outBodies );
	unique<Collider> MakeMesh();

	// Note: The ones of the .collider, while every body is in its place at rest
	void AddJoints();

	void UpdateLocalPose();

	// Note: The frictions, the restitution and the flags, of each shape that has none in its .collider
	void UpdateColliderSettings();

	// Note: The type, the locked rotation, the mass, whether they can sleep or touch each other, and the initial velocity
	void UpdateBodySettings();

	// Note: Where the entity is
	void UpdateActorPoseFromEntity();

	// Note: Those of the .collider, which only move with several bodies
	void SetActorBones();

	ColliderType   m_ColliderType = ColliderType::Box;
	RigidTransform m_LocalPose;
	Vec3           m_Size   = Vec3::V_One;
	float          m_Radius = 0.5f;
	float          m_Height = 2.0f;

	// Note: Of the local pose in the inspector
	Inspector::ShownAngles m_Editor_ShownAngles;

	// Note: Of a compound
	ResourceRef<ColliderAsset> m_Collider;

	float          m_Friction        = 0.5f;
	float          m_Restitution     = 0.0f;
	float          m_RollingFriction = 0.01f;
	CollisionFlags m_CollisionFlags;

	BodyType m_BodyType      = BodyType::Static;
	float    m_Mass          = 1.0f;
	bool     m_bLockedX      = false;
	bool     m_bLockedY      = false;
	bool     m_bLockedZ      = false;
	bool     m_bCanSleep     = true;
	bool     m_bSelfCollides = true;
	Vec3     m_InitialLinearVelocity;
	Vec3     m_InitialAngularVelocity;
};
