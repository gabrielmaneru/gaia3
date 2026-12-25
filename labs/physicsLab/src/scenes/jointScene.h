#pragma once

#include "entityScene.h"

#include <core/physics/joints/ballJoint.h>
#include <core/physics/joints/hingeJoint.h>
#include <core/physics/joints/springJoint.h>
#include <core/physics/physicsActor.h>
#include <core/system/types.h>

#include <vector>

class PhysicsComponent;

// Entities held together by joints, and an entity with joints of its own
class JointScene : public EntityScene
{
public:
	JointScene();

	const char* GetName() const override { return "Joints"; }

	void Open() override;
	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;

	// Note: Pushes the body that was clicked
	void OnClicked( const Ray& ray ) override { PushAt( ray, m_Push ); }

private:
	// Note: In the order that the constructor adds them
	enum class Setup : u8
	{
		Pendulum,
		Chain,
		FallingChain,
		Door,
		Springs,
		Platform,
		Table,

		// Note: From here they have ragdolls
		Ragdoll,
		Hanging,
		Crowd,
		Count
	};

	Setup GetOpenSetup() const { return static_cast<Setup>( GetSetup() ); }

	void Build() override;
	void Clear() override;

	// Note: A loose chain that begins at start and goes along direction. Each link is a child of the last one
	std::vector<PhysicsActor*> AddChain( const Vec3& start, const Vec3& direction, int linkCount );

	void BuildChain();

	// Note: A ragdoll that hangs by one hand from a crane
	void BuildHanging();

	// Note: Chooses the joint of the ragdoll that the details show, and takes its settings
	void SelectLimb( int limb );
	void ApplyLimb();

	void BuildDoor();

	// Note: Sets the settings of the door on its joint
	void UpdateDoor();

	// Note: Turns the motor around at each end. When the door closes, the balls go back to its way
	void MoveDoor();
	void PlaceBalls();

	// Note: Some stairs, with a ragdoll at the top that is about to fall down
	void BuildStairs();

	// Note: Pyramids of boxes and ragdolls in turns, which fall and then sleep
	void BuildCrowd();
	void AddPyramid( const Vec3& place );
	void ThrowBall();

	// Note: Replaces the last ragdoll
	void AddRagdoll( const RigidTransform& place, const Vec3& velocity, const Vec3& turning );

	// Note: Drops the ragdoll from high over the stairs, with a different turn and spin each time
	void  DropRagdoll();
	void  UpdateRagdoll();
	float GetFastestPart() const;

	// Note: A row of weights where each one swings twice as fast as the last, and another row with more and more damping
	void BuildSprings();
	void BuildPlatform();
	void UpdatePlatform();

	// Note: Puts the ball over another side of the platform each time
	void         DropBall();
	SpringJoint& AddSpring( PhysicsActor& actor, const Vec3& onWorld, const Vec3& onBody );

	// Note: A table that hangs from four chains, which hang from the world or from a crane that goes from side to side
	void BuildTable();
	void AddCrane( const Vec3& bottom, const Vec3& size );
	void UpdateCrane();

	// Note: Each one draws the settings of its setup
	void DrawLimbSettings();
	void DrawDoorSettings();
	void DrawRagdollSettings();
	void DrawPlatformSettings();
	void DrawTableSettings();

	PhysicsActor& AddMoving( Entity& entity, float mass );

	// Note: second becomes a child of first. When first is null, second is joined to the world
	BallJoint& AddBall( PhysicsActor* first, PhysicsActor& second, const RigidTransform& place );

	float GetMostStretched() const;

	int   m_LinkCount = 10;
	float m_Weight    = 10.0f;
	float m_Push      = 5.0f;

	// Note: The chosen joint of the hanging ragdoll and its settings, in degrees. The lean is from how the joint was
	int   m_Limb         = 0;
	Quat  m_LimbMiddle   = Quat::V_Identity;
	float m_Cone         = 0.0f;
	float m_ConeLean     = 0.0f;
	float m_LowestTwist  = 0.0f;
	float m_HighestTwist = 0.0f;
	float m_Friction     = 0.0f;

	// Note: The door's settings, in degrees, with the motor in degrees per second
	float m_LowestAngle  = 0.0f;
	float m_HighestAngle = 110.0f;
	float m_DoorFriction = 1.0f;
	float m_MotorSpeed   = 60.0f;
	float m_MotorTorque  = 40.0f;
	bool  m_bOpening     = true;

	float m_RagdollFriction = 3.0f;
	float m_Throw           = 6.0f;
	int   m_DropCount       = 0;

	// Note: The platform's settings
	float m_Frequency = 1.0f;
	float m_Damping   = 0.1f;
	float m_Longest   = 2.0f;

	// Note: The table's settings
	bool  m_bHasCrane      = true;
	float m_CraneSpeed     = 1.5f;
	float m_CraneDirection = 1.0f;

	int m_CrowdAcross = 3;

	bool m_bDrawJoints  = true;
	bool m_bShowIslands = false;

	// Note: The joints between two entities or with the world. The actors own them
	std::vector<BallJoint*>   m_Balls;
	std::vector<SpringJoint*> m_Springs;
	HingeJoint*               m_Door = nullptr;

	// Note: Null in the setups without a ragdoll
	Entity*       m_Ragdoll = nullptr;
	PhysicsActor* m_Table   = nullptr;
	PhysicsActor* m_Crane   = nullptr;

	// Note: In the way of the door, or the one that falls on the platform
	std::vector<PhysicsActor*> m_LooseBalls;
};
