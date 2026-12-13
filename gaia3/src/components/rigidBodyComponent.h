#pragma once

#include <components/colliderComponent.h>
#include <physics/rigidBody.h>
#include <scene/componentFactory.h>
#include <scene/entity.h>

// Moves its entity as a rigid body of the level's PhysicsWorld, with the inertia of its ColliderComponent's shape
class RigidBodyComponent : public Component, public RigidBody
{
	RTTI_DECLARE_COMP( RigidBodyComponent, Component )
public:
	void OnAddComponent() override;
	void OnRemoveComponent() override;
	void OnPropertyChanged( std::string_view propertyName ) override;

	void DrawInspector() override;

	void SetMass( float mass );

private:
	void OnInterpolatedPoseChanged() override;
	void OnTransformChanged( const TransformChanged& event );
	void OnColliderChanged( const ColliderChanged& event );

	// Note: Null without a collider
	void UpdateShape( const ColliderComponent* collider );
	void PlaceAtEntity();

	// Note: Its center of mass and the axes of its inertia, from the entity without its scale
	RigidTransform m_LocalPose;

	// Note: While the body moves its entity, which would otherwise move the body back
	bool m_bMovingEntity = false;
};
