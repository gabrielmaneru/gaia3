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

// Makes an actor in the level's PhysicsWorld for its entity, with a shape that is scaled with the entity. It is static by default, like a
// wall. A .collider makes one compound, with one or more bodies and the joints between them. The entity follows the first body, and the
// bones of its model follow all of them
class PhysicsComponent : public Component
{
	RTTI_DECLARE_COMP( PhysicsComponent, Component )
public:
	void OnAddComponent() override;
	void OnRemoveComponent() override;

	void Editor_OnPropertyChanged( std::string_view propertyName ) override;
	void Editor_DrawInspector() override;

	// Note: These set the shape. A game only uses the shape that was saved
	void Editor_SetSphere( float radius );
	void Editor_SetBox( const Vec3& size );

	// Note: height is the height of the whole capsule, with its round ends
	void Editor_SetCapsule( float radius, float height );
	void Editor_SetCylinder( float radius, float height );

	// Note: Uses the triangles of the entity's model, without its pose. Only for what never moves, like a floor or the walls of a level
	void Editor_SetMesh();

	// Note: Uses a .collider made in the Model Editor. Its shapes are solid, so it can also move
	void Editor_SetCompound( std::string_view colliderName );

	ColliderType GetColliderType() const { return m_ColliderType; }

	// Note: Null when the shape isn't a compound or its file isn't loaded
	const ColliderData* GetColliderData() const;

	// Note: The place of the bodies in the entity, before the entity's scale
	const RigidTransform& GetLocalPose() const { return m_LocalPose; }
	void                  SetLocalPose( const RigidTransform& pose );

	const CollisionFlags& GetCollisionFlags() const { return m_CollisionFlags; }
	void                  SetCollisionFlags( const CollisionFlags& flags );
	void                  SetFriction( float friction );
	void                  SetRestitution( float restitution );
	void                  SetRollingFriction( float friction );

	// Note: Shared by all the bodies
	BodyType GetBodyType() const { return m_BodyType; }
	void     SetBodyType( BodyType type );
	void     SetLockedRotation( bool bX, bool bY, bool bZ );
	void     SetCanSleep( bool bCanSleep );

	// Note: Whether the bodies of the actor collide with each other, when it has several
	void SetSelfCollides( bool bSelfCollides );

	// Note: The mass of the whole actor. Each body gets a part of it by its volume and density
	void SetMass( float mass );

	// Note: Added to the velocity of the actor in its first step. Both are saved with the level
	void SetInitialLinearVelocity( const Vec3& velocity );
	void SetInitialAngularVelocity( const Vec3& velocity );

protected:
	// Note: The actor of the entity, or null without an entity. It is always the same one, but a change of the shape or of the entity's scale
	// makes its other bodies and its joints again in their rest pose. Their indices are the ones in the .collider
	PhysicsActor* GetActor() const;

private:
	void OnTransformChanged( const TransformChanged& event );
	void OnModelChanged( const ModelChanged& event );

	void Editor_DrawShapeInspector();
	void Editor_DrawSurfaceInspector();
	void Editor_DrawBodyInspector();

	PhysicsWorld& GetWorld() const;

	// Note: Updates what depends on the type, the sizes, the local pose or the entity's scale
	void UpdateShape();

	// Note: Uses the entity's scale and the settings of the component. outBodies has the body of each shape. Spheres, capsules and cylinders
	// stay round, and grow with the largest scale across them
	unique<Collider> MakeActorCollider( std::vector<u32>& outBodies );
	unique<Collider> MakeMesh();

	// Note: Adds the joints of the .collider. Every body has to be in its rest pose
	void AddJoints();

	void UpdateLocalPose();

	// Note: Sets the frictions, the restitution and the flags of each shape whose .collider doesn't have its own
	void UpdateColliderSettings();

	// Note: Sets the type, the locked rotation, the mass, whether bodies can sleep or touch each other, and the initial velocity
	void UpdateBodySettings();

	// Note: Moves the actor to the entity
	void UpdateActorPoseFromEntity();

	// Note: Sets the bones that the bodies of the .collider move. Only actors with several bodies move bones
	void SetActorBones();

	ColliderType   m_ColliderType = ColliderType::Box;
	RigidTransform m_LocalPose;
	Vec3           m_Size   = Vec3::V_One;
	float          m_Radius = 0.5f;
	float          m_Height = 2.0f;

	// Note: For the rotation of the local pose in the inspector
	Inspector::ShownAngles m_Editor_ShownAngles;

	// Note: Only for a compound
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
