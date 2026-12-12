#pragma once

#include <physics/collider.h>
#include <scene/componentFactory.h>
#include <system/resourceRef.h>

#include <string_view>

class ColliderComponent;
class Model;
struct TransformChanged;

// Sent by an entity when its collider is added, changed or removed
struct ColliderChanged
{
	// Note: Null once removed
	ColliderComponent* collider = nullptr;
};

// The shape of an entity in the level's PhysicsWorld, which its scale stretches. Without a RigidBodyComponent it is
// static
class ColliderComponent : public Component, public Collider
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

	// Note: The model's triangles, as built. For something that never moves, like a floor or a level's walls
	void SetMesh( std::string_view modelName );

	// Note: From the entity's position, before its scale
	void SetCenter( const Vec3& center );

	ColliderType GetType() const { return m_Type; }

	// Note: The body of its entity, null to leave it
	void AttachBody( RigidBody* body );

private:
	void OnTransformChanged( const TransformChanged& event );

	// Note: With the entity's scale. A sphere and a capsule stay round, growing with the largest one across
	ColliderShape MakeShape();

	void UpdateShape();
	void PlaceAtEntity();

	ColliderType m_Type   = ColliderType::Box;
	Vec3         m_Center = Vec3::V_Zero;
	Vec3         m_Size   = Vec3::V_One;
	float        m_Radius = 0.5f;
	float        m_Height = 2.0f;

	// Note: Of a mesh
	ResourceRef<Model> m_Model;
};
