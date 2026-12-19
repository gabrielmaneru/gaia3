#pragma once

#include <editor/inspector.h>
#include <math/rigidTransform.h>
#include <physics/collider/collider.h>
#include <scene/componentFactory.h>
#include <system/resourceRef.h>

#include <string_view>
#include <vector>

class ColliderAsset;
class ColliderComponent;
class Model;
struct ColliderData;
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

	// Note: Which body of each, always 0 for one with a single body
	u32 ownBody   = 0;
	u32 otherBody = 0;
};

// Note: Also when the other entity or its collider is removed, so the id may not find anything
struct CollisionEnded
{
	u64 entityId  = 0;
	u32 ownBody   = 0;
	u32 otherBody = 0;
};

// Owns the collider of an entity in the level's PhysicsWorld, which its scale stretches, or one for each body of a .collider.
// Without a RigidBodyComponent they are static
class ColliderComponent : public Component, public ColliderListener
{
	RTTI_DECLARE_COMP( ColliderComponent, Component )
public:
	ColliderComponent();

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

	// Note: A .collider's bodies, from the Model Editor. Solid, so they can also move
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

	// Note: What each body is in the PhysicsWorld, made from the settings here. Others once the type or how many there are changes
	u32             GetColliderCount() const { return static_cast<u32>( m_PhysicsColliders.size() ); }
	const Collider& GetCollider( u32 body = 0 ) const { return *m_PhysicsColliders[body]; }

	// Note: Null unless it is a compound with its file
	const ColliderData* GetColliderData() const;

	// Note: Of a collider that a query found, null when it isn't a component
	static Entity* GetEntity( const Collider* collider );

	// Note: Which body of its entity it is, 0 when it isn't a component
	static u32 GetBodyIndex( const Collider* collider );

	// Note: Null to leave it. PlaceAtEntity afterwards
	void AttachBody( u32 index, RigidBody* body ) { m_PhysicsColliders[index]->SetBody( body ); }

	// Note: Also for when its bodies have moved
	void PlaceAtEntity();

private:
	void OnCollisionStarted( Collider& collider, Collider& other ) override;
	void OnCollisionEnded( Collider& collider, Collider& other ) override;
	void OnTransformChanged( const TransformChanged& event );

	void AddToWorld();
	void RemoveFromWorld();

	// Note: One for each body
	void MakeColliders();

	// Note: The type, the sizes and where it is
	void UpdateShape();

	// Note: With the entity's scale. A sphere, a capsule and a cylinder stay round, growing with the largest one across
	void UpdateSizes();
	void UpdateMesh();
	void UpdateCompound();

	// Note: The frictions, the restitution and the flags, of each shape that has none in its .collider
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

	std::vector<unique<Collider>> m_PhysicsColliders;
};
