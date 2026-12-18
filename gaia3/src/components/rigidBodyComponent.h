#pragma once

#include <components/colliderComponent.h>
#include <physics/rigidBody.h>
#include <scene/componentFactory.h>
#include <scene/entity.h>

// Moves its entity as a rigid body of the level's PhysicsWorld, with the place and the inertia of its ColliderComponent's shape
class RigidBodyComponent : public Component, public RigidBody
{
	RTTI_DECLARE_COMP( RigidBodyComponent, Component )
public:
	void OnAddComponent() override;
	void OnRemoveComponent() override;
	void OnPropertyChanged( std::string_view propertyName ) override;

	void DrawInspector() override;

	void SetMass( float mass );

	// Note: The ones it has from the first step it takes, on top of any it was given before. They are saved with the level
	void SetInitialLinearVelocity( const Vec3& velocity ) { m_InitialLinearVelocity = velocity; }
	void SetInitialAngularVelocity( const Vec3& velocity ) { m_InitialAngularVelocity = velocity; }

private:
	void OnFirstStep() override;
	void OnInterpolatedPoseChanged() override;
	void OnTransformChanged( const TransformChanged& event );
	void OnColliderChanged( const ColliderChanged& event );

	// Note: Null without a collider
	void UpdateMass( const ColliderComponent* collider );
	void PlaceAtEntity();

	Vec3 m_InitialLinearVelocity;
	Vec3 m_InitialAngularVelocity;

	// Note: The body's place from the entity, its collider's with the scale
	RigidTransform m_LocalPose;

	// Note: While the body moves its entity, which would otherwise move the body back
	bool m_bMovingEntity = false;
};
