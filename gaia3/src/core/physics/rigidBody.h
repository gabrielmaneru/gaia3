#pragma once

#include <core/math/rigidTransform.h>
#include <core/physics/bodyMass.h>
#include <core/physics/massProperties.h>
#include <core/system/types.h>

class PhysicsActor;
class SolverBody;

// A solid that moves and turns around its center of mass, which can be anywhere in it
class RigidBody
{
public:
	RigidBody( PhysicsActor& actor, u32 index );
	RigidBody( const RigidBody& ) = delete;

	// Note: The one that has it, and its number there. What it does in the world and what changes it are functions of its actor, with
	// that number
	PhysicsActor* GetActor() const { return m_Actor; }
	u32           GetIndex() const { return m_Index; }

	BodyType GetType() const { return m_Mass.type; }

	// Note: In its actor's space, which has the only pose in the world, as its center of mass
	const RigidTransform& GetLocalPose() const { return m_LocalPose; }
	Vec3                  GetLocalCentroid() const;

	// Note: How far its shapes can move in the step the PhysicsWorld takes, so a contact is found before they get there
	float GetReach() const { return m_Reach; }

	// Note: Once it has taken a step while not Static
	bool HasSimulated() const { return m_bSimulated; }

	// Note: The PhysicsWorld doesn't move it until something wakes it, together with those that touch it and the others of its actor. It
	// has no velocity
	bool IsAsleep() const { return m_bAsleep; }

	// Note: Which one of PhysicsWorld::GetIslands it is in, for a Dynamic one
	u32 GetIslandIndex() const { return m_IslandIndex; }

	// Note: For one that can be slower than what counts as still, under 5 cm/s. Those that touch it don't sleep either
	bool CanSleep() const { return m_bCanSleep; }

	float GetMass() const { return m_Mass.mass; }

	// Note: 0 unless Dynamic, as if the others had endless mass
	float GetInverseMass() const { return m_Mass.GetInverseMass(); }

	// Note: For its whole mass, around axes that turn with the body, in its space
	Vec3        GetInertia() const { return m_Mass.inertia; }
	const Quat& GetInertiaAxes() const { return m_Mass.inertiaAxes; }

	// Note: Around those axes of the world nothing turns it while it is Dynamic, and it stops turning around them
	bool HasLockedRotation() const { return m_Mass.HasLockedRotation(); }

private:
	friend class IslandFinder;
	friend class PhysicsActor;
	friend class PhysicsWorld;
	friend class Solver;

	RigidBody& operator=( const RigidBody& ) = default;

	// Note: In the place of another, with its type and its mass, and as fast. Without its forces
	void StartAs( const RigidBody& other );

	// Note: The ones of its collider. Asserts the mass and the inertia are above 0. The body stays in its place, and its points go on at the
	// same velocity
	void SetMassProperties( float mass, const MassProperties& properties );

	// Note: From where it is now. Its points go on at the same velocity, as if it had always been there
	void MoveLocalPose( const RigidTransform& pose );

	// Note: When its axes in the world become others, for its velocity there to stay the same
	void TurnVelocity( const Quat& previous, const Quat& orientation );

	void GatherForces( float deltaTime );
	void AverageForces( float gatheredTime );
	void ClearForces();

	void UpdateReach( const Vec3& gravity, float stepTime );

	// Note: What the solver needs of it and what it leaves, which doesn't wake it. In the island's space, that has the world's axes
	SolverBody MakeSolverBody( const RigidTransform& pose ) const;
	void       TakeVelocityFromSolver( const SolverBody& solved, const Quat& previousOrientation );

	// Note: Still for long enough to sleep
	bool  IsAtRest() const;
	void  FallAsleep();
	void  UpdateStillTime( float stepTime );
	float GetOverallSpeed() const;

	PhysicsActor* m_Actor = nullptr;
	u32           m_Index = 0;

	BodyMass m_Mass;

	// Note: Measured in the world but written in the body's own axes
	Vec3 m_LinearVelocity;
	Vec3 m_AngularVelocity;

	// Note: In its actor's space, after the last step, after the one before, and between both. Those of the first one are always the same
	RigidTransform m_LocalPose;
	RigidTransform m_PrevLocalPose;
	RigidTransform m_InterpolatedLocalPose;

	bool m_bSimulated = false;

	// Note: How long it and those that touch it have been still
	float m_StillTime = 0.0f;
	bool  m_bAsleep   = false;
	bool  m_bCanSleep = true;

	// Note: Half as long as the box of its shapes
	float m_Radius = 0.0f;
	float m_Reach  = 0.0f;

	// Note: Its place in the list that the IslandFinder or the Solver works with, to find it there
	u32 m_ListIndex = 0;

	u32 m_IslandIndex = 0;

	Vec3 m_Force;
	Vec3 m_Torque;

	// Note: Each force times how long it pushed, since the last step
	Vec3 m_GatheredForce;
	Vec3 m_GatheredTorque;
};
