#pragma once

#include "entityScene.h"

#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/hingeJoint.h>
#include <core/physics/joints/springJoint.h>
#include <core/physics/physicsActor.h>
#include <core/system/types.h>

#include <vector>

class PhysicsComponent;

// Entities held together by joints, and one with joints of its own
class JointScene : public EntityScene
{
public:
	const char* GetName() const override { return "Joints"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;

	// Note: Pushes the body under it
	void OnClicked( const Ray& ray ) override { PushAt( ray, m_Push ); }

private:
	enum class Setup : u8
	{
		Pendulum,
		Chain,
		FallingChain,
		Arm,
		Door,
		Ragdoll,
		Springs,
		Platform,
		Table,
		Count
	};

	void Build() override;
	void Clear() override;

	// Note: From start along direction, loose. Each link is a child of the one before
	std::vector<PhysicsActor*> AddChain( const Vec3& start, const Vec3& direction, int linkCount );
	void                       BuildArm();

	// Note: To the joint of the arm
	void UpdateArm();

	void BuildDoor();
	void UpdateDoor();

	// Note: At the top of some stairs, about to fall down them
	void BuildStairs();

	// Note: Instead of the one there was
	void AddRagdoll( const RigidTransform& place, const Vec3& velocity, const Vec3& turning );

	// Note: High over the stairs, turned and turning in another way each time
	void  DropRagdoll();
	void  UpdateRagdoll();
	float GetFastestPart() const;

	// Note: A row of weights, each one swinging twice as fast as the last, and another with more and more damping
	void         BuildSprings();
	void         BuildPlatform();
	void         UpdatePlatform();
	SpringJoint& AddSpring( PhysicsActor& actor, const Vec3& onWorld, const Vec3& onBody );

	// Note: Hanging from four chains, which hang from the world or from a crane that goes from side to side
	void BuildTable();
	void UpdateCrane();

	// Note: Only what the setup has
	void DrawArmSettings();
	void DrawDoorSettings();
	void DrawRagdollSettings();
	void DrawPlatformSettings();
	void DrawTableSettings();

	PhysicsActor& AddMoving( Entity& entity, float mass );

	// Note: The second is a child of the first, or is locked to the world when that is null
	BallJoint& AddBall( PhysicsActor* first, PhysicsActor& second, const RigidTransform& place );

	float GetMostStretched() const;

	Setup m_Setup     = Setup::Pendulum;
	int   m_LinkCount = 10;
	float m_Weight    = 10.0f;
	float m_Push      = 5.0f;

	// Note: Of the arm, in degrees
	float m_Cone         = 45.0f;
	float m_ConeLean     = 0.0f;
	float m_LowestTwist  = -30.0f;
	float m_HighestTwist = 60.0f;
	float m_Friction     = 1.0f;

	// Note: Of the door, in degrees, with a motor in degrees per second
	float m_LowestAngle  = 0.0f;
	float m_HighestAngle = 110.0f;
	float m_DoorFriction = 1.0f;
	float m_MotorSpeed   = 60.0f;
	float m_MotorTorque  = 0.0f;

	float m_RagdollFriction = 3.0f;
	float m_Throw           = 6.0f;
	int   m_DropCount       = 0;

	// Note: Of the platform
	float m_Frequency = 2.0f;
	float m_Damping   = 0.2f;
	float m_Longest   = 2.0f;

	// Note: Of the table
	bool  m_bHasCrane  = false;
	float m_CraneSpeed = 1.0f;

	bool m_bDrawJoints  = true;
	bool m_bShowIslands = false;

	// Note: Between different entities, or with the world. Their actors own them
	std::vector<BallJoint*>   m_Balls;
	std::vector<SpringJoint*> m_Springs;
	HingeJoint*               m_Door = nullptr;

	// Note: Null in the other setups
	Entity*       m_Ragdoll = nullptr;
	PhysicsActor* m_Table   = nullptr;
	PhysicsActor* m_Crane   = nullptr;
};
