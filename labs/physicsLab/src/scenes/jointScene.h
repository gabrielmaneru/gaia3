#pragma once

#include "entityScene.h"

#include <core/types.h>
#include <physics/joints/ballJoint.h>
#include <physics/joints/hingeJoint.h>
#include <physics/joints/springJoint.h>
#include <physics/rigidBody.h>

#include <vector>

class RigidBodyComponent;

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
		Count
	};

	void Build() override;
	void Clear() override;

	// Note: From start along direction, held to the world at its start. Returns the last link
	RigidBody& AddChain( const Vec3& start, const Vec3& direction );
	void       BuildArm();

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
	SpringJoint& AddSpring( RigidBody* body, const Vec3& onWorld, const Vec3& onBody );

	// Note: Only what the setup has
	void DrawArmSettings();
	void DrawDoorSettings();
	void DrawRagdollSettings();
	void DrawPlatformSettings();

	RigidBody& AddBody( Entity& entity, float mass );
	BallJoint& AddBall( RigidBody* first, RigidBody* second, const RigidTransform& place );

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

	bool m_bDrawJoints  = true;
	bool m_bShowIslands = false;

	// Note: Between different entities, or with the world
	std::vector<unique<BallJoint>>   m_Balls;
	std::vector<unique<SpringJoint>> m_Springs;
	unique<HingeJoint>               m_Door;

	// Note: Null in the other setups
	RigidBodyComponent* m_Ragdoll = nullptr;
};
