#pragma once

#include <components/colliderComponent.h>
#include <core/types.h>
#include <gfx/model/skeleton.h>
#include <physics/joints/joint.h>
#include <physics/rigidBody.h>
#include <scene/componentFactory.h>
#include <scene/entity.h>

#include <string_view>
#include <vector>

// Moves its entity as a rigid body of the level's PhysicsWorld, with the place and the inertia of its ColliderComponent's shape.
// With a .collider of several bodies it has one for each, and the joints between them. The entity goes with the first one, and the
// bones of its model with all of them
class RigidBodyComponent : public Component
{
	RTTI_DECLARE_COMP( RigidBodyComponent, Component )
public:
	RigidBodyComponent();

	void OnAddComponent() override;
	void OnRemoveComponent() override;
	void OnPropertyChanged( std::string_view propertyName ) override;

	void DrawInspector() override;

	// Note: Known by their index in the .collider. The first one is always the same, and the others and the joints are made again
	// at rest when the collider or the entity's scale changes
	u32              GetBodyCount() const { return static_cast<u32>( m_Bodies.size() ); }
	RigidBody&       GetBody( u32 index = 0 ) { return *m_Bodies[index]; }
	const RigidBody& GetBody( u32 index = 0 ) const { return *m_Bodies[index]; }
	u32              GetJointCount() const { return static_cast<u32>( m_Joints.size() ); }
	Joint&           GetJoint( u32 index ) { return *m_Joints[index]; }

	// Note: With several bodies, they place the bones of the entity's model instead of an animation
	bool PosesBones() const { return m_Bodies.size() > 1; }

	// Note: Where they put their bones now, in the space of a model with that skeleton
	std::vector<PlacedBone> GetPlacedBones( const SkeletonData& skeletonData ) const;

	// Note: For every body
	BodyType GetType() const { return m_Type; }
	void     SetType( BodyType type );
	void     SetLockedRotation( bool bX, bool bY, bool bZ );
	void     SetCanSleep( bool bCanSleep );

	// Note: The whole one, that each body has a share of by its volume and density
	void SetMass( float mass );

	// Note: As if they were one solid, around the center of mass of all of them
	void SetVelocity( const Vec3& linear, const Vec3& angular );
	Vec3 GetCentroid() const;

	// Note: The ones it has from the first step it takes, on top of any it was given before. They are saved with the level
	void SetInitialLinearVelocity( const Vec3& velocity ) { m_InitialLinearVelocity = velocity; }
	void SetInitialAngularVelocity( const Vec3& velocity ) { m_InitialAngularVelocity = velocity; }

private:
	// Tells its component what the PhysicsWorld does with it
	class EntityBody : public RigidBody
	{
	public:
		explicit EntityBody( RigidBodyComponent& component )
		    : m_Component( component ) {}

	private:
		void OnFirstStep() override { m_Component.OnFirstStep( *this ); }
		void OnInterpolatedPoseChanged() override { m_Component.OnInterpolatedPoseChanged( *this ); }
		void OnWorldUpdated() override { m_Component.OnWorldUpdated( *this ); }

		RigidBodyComponent& m_Component;
	};

	void OnFirstStep( RigidBody& body );
	void OnInterpolatedPoseChanged( const RigidBody& body );
	void OnWorldUpdated( const RigidBody& body );
	void OnTransformChanged( const TransformChanged& event );
	void OnColliderChanged( const ColliderChanged& event );

	// Note: They start where the first one is, and as fast
	void AddOtherBodies( ColliderComponent& collider );
	void RemoveOtherBodies();

	// Note: While every body is in its place at rest
	void AddJoints( const ColliderComponent& collider );

	// Note: Null without a collider
	void UpdateMass( const ColliderComponent* collider );

	// Note: The type, the locked rotation and whether they can sleep
	void UpdateSettings();
	void PlaceAtEntity();
	void PoseBones();

	BodyType m_Type      = BodyType::Dynamic;
	float    m_Mass      = 1.0f;
	bool     m_bLockedX  = false;
	bool     m_bLockedY  = false;
	bool     m_bLockedZ  = false;
	bool     m_bCanSleep = true;
	Vec3     m_InitialLinearVelocity;
	Vec3     m_InitialAngularVelocity;

	std::vector<unique<EntityBody>> m_Bodies;
	std::vector<unique<Joint>>      m_Joints;

	// Note: Where the bodies are from the entity at rest, the collider's local pose with the scale
	RigidTransform m_LocalPose;

	// Note: Since the bones were last placed
	bool m_bBodiesMoved = true;

	// Note: While the first body moves its entity, which would otherwise move the bodies back
	bool m_bMovingEntity = false;
};
