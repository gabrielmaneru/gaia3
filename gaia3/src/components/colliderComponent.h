#pragma once

#include <editor/inspector.h>
#include <math/rigidTransform.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/collider.h>
#include <scene/componentFactory.h>
#include <system/resourceRef.h>

#include <string_view>

class ColliderAsset;
class ColliderComponent;
class Model;
struct TransformChanged;

// Sent by an entity when its collider is added, changed or removed
struct ColliderChanged
{
	// Note: Null once removed
	ColliderComponent* collider = nullptr;
};

// Sent by both entities of two colliders whose response is Detect, once the physics has stepped, with the id of the
// other one. Those that are pushed apart send nothing
struct CollisionStarted
{
	u64 entityId = 0;
};

// Note: Also when the other entity or its collider is removed, so the id may not find anything
struct CollisionEnded
{
	u64 entityId = 0;
};

// Owns the collider of an entity in the level's PhysicsWorld, which its scale stretches. Without a RigidBodyComponent it
// is static
class ColliderComponent : public Component, public ColliderListener
{
	RTTI_DECLARE_COMP( ColliderComponent, Component )
public:
	void OnAddComponent() override;
	void OnRemoveComponent() override;
	void OnPropertyChanged( std::string_view propertyName ) override;

	void DrawInspector() override;

	void SetSphere( float radius );
	void SetBox( const Vec3& size );

	// Note: height is the whole capsule's, round ends included
	void SetCapsule( float radius, float height );
	void SetCylinder( float radius, float height );

	// Note: The model's triangles, as built. For something that never moves, like a floor or a level's walls
	void SetMesh( std::string_view modelName );

	// Note: A .collider's pieces, from the Model Editor. Solid, so it can also move
	void SetCompound( std::string_view colliderName );

	// Note: Where the collider and its body are from the entity, which is their pivot. Before the entity's scale
	const RigidTransform& GetLocalPose() const { return m_LocalPose; }
	void                  SetLocalPose( const RigidTransform& pose );

	// Note: The entity's scale moves it, and never turns it
	RigidTransform GetScaledLocalPose() const;

	const CollisionFlags& GetCollisionFlags() const { return m_CollisionFlags; }
	void                  SetCollisionFlags( const CollisionFlags& flags );
	void                  SetFriction( float friction );
	void                  SetRestitution( float restitution );
	void                  SetRollingFriction( float friction );

	ColliderType GetType() const { return m_Type; }

	// Note: What it is in the PhysicsWorld, made from the settings here. Another one once the type changes
	const Collider& GetCollider() const { return *m_PhysicsCollider; }

	// Note: Of a collider that a query found, null when it isn't a component
	static Entity* GetEntity( const Collider* collider );

	// Note: The body of its entity, null to leave it
	void AttachBody( RigidBody* body );

	// Note: Also for when its body has moved
	void PlaceAtEntity();

private:
	void OnCollisionStarted( Collider& other ) override;
	void OnCollisionEnded( Collider& other ) override;
	void OnTransformChanged( const TransformChanged& event );

	void AddToWorld();

	// Note: The type, the sizes and where it is
	void UpdateShape();

	// Note: With the entity's scale. A sphere, a capsule and a cylinder stay round, growing with the largest one across
	void UpdateSizes();
	void UpdateMesh();
	void UpdateCompound();

	// Note: The frictions, the restitution and the flags, of each piece that has none in its .collider
	void UpdateSettings();

	ColliderType   m_Type = ColliderType::Box;
	RigidTransform m_LocalPose;
	Vec3           m_Size   = Vec3::V_One;
	float          m_Radius = 0.5f;
	float          m_Height = 2.0f;

	// Note: Of the local pose in the inspector
	Inspector::ShownAngles m_ShownAngles;

	// Note: Of a mesh
	ResourceRef<Model> m_Model;

	// Note: Of a compound
	ResourceRef<ColliderAsset> m_Collider;

	float          m_Friction        = 0.5f;
	float          m_Restitution     = 0.0f;
	float          m_RollingFriction = 0.01f;
	CollisionFlags m_CollisionFlags;

	unique<Collider> m_PhysicsCollider = new_unique<BoxCollider>();
};
