#pragma once

#include <core/math/rigidTransform.h>
#include <core/physics/bodyMass.h>
#include <core/physics/massProperties.h>
#include <core/system/types.h>

class PhysicsActor;
class SolverBody;

// A solid that moves and turns around its center of mass, which can be anywhere in its space
class RigidBody
{
public:
	RigidBody( PhysicsActor& actor, u32 index );
	RigidBody( const RigidBody& ) = delete;

	// Note: The actor that owns the body, and the body's index in it. To move, push or change a body, use the functions of its actor with that
	// index
	PhysicsActor* GetActor() const { return m_Actor; }
	u32           GetIndex() const { return m_Index; }

	BodyType GetType() const { return m_Mass.type; }

	// Note: In the actor's space, like its center of mass
	const RigidTransform& GetLocalPose() const { return m_LocalPose; }
	Vec3                  GetLocalCentroid() const;

	// Note: How far its shapes can move in the next step, to find contacts before they get there
	float GetReach() const { return m_Reach; }

	// Note: Whether it has taken a step since it isn't Static
	bool HasSimulated() const { return m_bSimulated; }

	// Note: A sleeping body has no velocity and isn't moved until something wakes it, together with the rest of its actor and what touches it
	bool IsAsleep() const { return m_bAsleep; }

	// Note: Only for a Dynamic body. The index of its island in PhysicsWorld::GetIslands
	u32 GetIslandIndex() const { return m_IslandIndex; }

	// Note: Turn it off for a body that can move slower than 5 cm/s, which counts as still. What touches it doesn't sleep either
	bool CanSleep() const { return m_bCanSleep; }

	float GetMass() const { return m_Mass.mass; }

	// Note: 0 unless Dynamic, as if the mass was endless
	float GetInverseMass() const { return m_Mass.GetInverseMass(); }

	// Note: The inertia for the whole mass, around axes that are in the body's space
	Vec3        GetInertia() const { return m_Mass.inertia; }
	const Quat& GetInertiaAxes() const { return m_Mass.inertiaAxes; }

	// Note: Nothing turns a Dynamic body around the locked axes of the world
	bool HasLockedRotation() const { return m_Mass.HasLockedRotation(); }

private:
	friend class IslandFinder;
	friend class PhysicsActor;
	friend class PhysicsWorld;
	friend class Solver;

	RigidBody& operator=( const RigidBody& ) = default;

	// Note: Copies the place, type, mass and velocity of another body, but not its forces
	void StartAs( const RigidBody& other );

	// Note: From the shapes on the body. The mass and the inertia have to be above 0. The body doesn't move, and its points keep their velocity
	void SetMassProperties( float mass, const MassProperties& properties );

	// Note: Moves the body. Its points keep their velocity, as if it had always been there
	void MoveLocalPose( const RigidTransform& pose );

	// Note: Keeps the velocity in the world the same when the body's rotation changes
	void TurnVelocity( const Quat& previous, const Quat& orientation );

	void GatherForces( float deltaTime );
	void AverageForces( float gatheredTime );
	void ClearForces();

	void UpdateReach( const Vec3& gravity, float stepTime );

	// Note: MakeSolverBody gives the solver what it needs, in the island's space, and the other function takes the result. Neither wakes the body
	SolverBody MakeSolverBody( const RigidTransform& pose ) const;
	void       TakeVelocityFromSolver( const SolverBody& solved, const Quat& previousOrientation );

	// Note: Whether it has been still for long enough to sleep
	bool  IsAtRest() const;
	void  FallAsleep();
	void  UpdateStillTime( float stepTime );
	float GetOverallSpeed() const;

	PhysicsActor* m_Actor = nullptr;
	u32           m_Index = 0;

	BodyMass m_Mass;

	// Note: The velocity in the world, written along the body's own axes
	Vec3 m_LinearVelocity;
	Vec3 m_AngularVelocity;

	// Note: In the actor's space: after the last step, after the one before, and between the two. The first body never moves in its actor
	RigidTransform m_LocalPose;
	RigidTransform m_PrevLocalPose;
	RigidTransform m_InterpolatedLocalPose;

	bool m_bSimulated = false;

	// Note: How long the body and what touches it have been still
	float m_StillTime = 0.0f;
	bool  m_bAsleep   = false;
	bool  m_bCanSleep = true;

	// Note: Half the diagonal of the box around its shapes
	float m_Radius = 0.0f;
	float m_Reach  = 0.0f;

	// Note: Its index in the list that the IslandFinder or the Solver is using
	u32 m_ListIndex = 0;

	u32 m_IslandIndex = 0;

	Vec3 m_Force;
	Vec3 m_Torque;

	// Note: Each force multiplied by the time it pushed, since the last step
	Vec3 m_GatheredForce;
	Vec3 m_GatheredTorque;
};
