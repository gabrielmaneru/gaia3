#pragma once

#include <core/types.h>
#include <math/rigidTransform.h>
#include <physics/massProperties.h>

enum class BodyType : u8
{
	Static,    // Never moves
	Kinematic, // Moves at its velocity, and nothing pushes it
	Dynamic    // Moved by gravity, forces and impulses
};

class RigidBody;

// Note: Whether the solver moves it. Those asleep are only with others asleep
bool CanPush( const RigidBody* body );

// A solid that moves and turns around its center of mass, which can be anywhere in it
class RigidBody
{
public:
	virtual ~RigidBody() = default;

	BodyType GetType() const { return m_Type; }
	void     SetType( BodyType type );

	const RigidTransform& GetPose() const { return m_Pose; }
	Quat                  GetOrientation() const { return m_Pose.rotation; }

	// Note: Its center of mass, in the world
	Vec3 GetCentroid() const { return m_MassPose.position; }

	// Note: Once it has taken a step while not Static
	bool HasSimulated() const { return m_bSimulated; }

	// Note: The PhysicsWorld doesn't move it until something wakes it, together with those that touch it. It has no velocity
	bool IsAsleep() const { return m_bAsleep; }

	// Note: What changes it here already does
	void WakeUp();

	// Note: For one that can be slower than what counts as still, under 5 cm/s. Those that touch it don't sleep either
	bool CanSleep() const { return m_bCanSleep; }
	void SetCanSleep( bool bCanSleep );

	// Note: Where to draw it, between its last two steps, see PhysicsWorld::Update
	const RigidTransform& GetInterpolatedPose() const { return m_InterpolatedPose; }

	// Note: Sets the interpolated pose. The body stays ahead of it by as much as it was
	void Place( const RigidTransform& pose );

	// Note: In the place of another, with its type and its mass, and each point as fast as the other's there. Without its forces
	void StartAs( const RigidBody& other );

	// Note: From where it is now. Its points go on at the same velocity, as if it had always been there
	void MovePose( const RigidTransform& offset );

	// Note: The linear one is the centroid's, and the angular one is in radians per second around its direction
	Vec3 GetLinearVelocity() const { return m_LinearVelocity; }
	Vec3 GetAngularVelocity() const { return m_AngularVelocity; }
	void SetLinearVelocity( const Vec3& velocity );
	void SetAngularVelocity( const Vec3& velocity );

	// Note: Around those axes of the world nothing turns it while it is Dynamic, and it stops turning around them. Placing
	// it still does
	void SetLockedRotation( bool bX, bool bY, bool bZ );
	bool HasLockedRotation() const { return m_bLockedX || m_bLockedY || m_bLockedZ; }

	// Note: How fast the point of the body at a place in the world moves
	Vec3 GetVelocityAt( const Vec3& point ) const;

	// Note: The ones of its collider. Asserts the mass and the inertia are above 0. The body stays in its place, and its
	// points go on at the same velocity
	void  SetMassProperties( float mass, const MassProperties& properties );
	float GetMass() const { return m_Mass; }

	// Note: For its whole mass, around axes that turn with the body
	Vec3 GetInertia() const { return m_Inertia; }
	Quat GetInertiaAxes() const { return m_MassPose.rotation; }

	// Note: 0 unless Dynamic, as if the others had endless mass. The same around a locked axis
	float GetInverseMass() const;
	Vec3  ApplyInverseInertia( const Vec3& angularMomentum ) const;

	// Note: Call them every frame they push. They act for that frame's time, whatever steps it takes
	void AddForce( const Vec3& force );
	void AddForceAt( const Vec3& force, const Vec3& point );
	void AddTorque( const Vec3& torque );

	// Note: Changes the velocity at once, like a hit
	void ApplyImpulse( const Vec3& impulse );
	void ApplyImpulseAt( const Vec3& impulse, const Vec3& point );

protected:
	// Note: Called by the PhysicsWorld once, right before the first step it takes while not Static
	virtual void OnFirstStep() {}

	// Note: Called by the PhysicsWorld at most once a frame, after all its steps
	virtual void OnInterpolatedPoseChanged() {}

	// Note: Called by the PhysicsWorld once a frame, when every body is already where to draw it
	virtual void OnWorldUpdated() {}

private:
	friend class IslandFinder;
	friend class PhysicsWorld;
	friend class Solver;
	friend struct ConstraintAxis;

	BodyType m_Type = BodyType::Dynamic;
	float    m_Mass = 1.0f;
	Vec3     m_LinearVelocity;
	Vec3     m_AngularVelocity;
	bool     m_bLockedX = false;
	bool     m_bLockedY = false;
	bool     m_bLockedZ = false;

	Vec3 RemoveLocked( const Vec3& vector ) const;
	Vec3 ApplyLockedInverseInertia( const Vec3& angularMomentum ) const;

	void SetOrientation( const Quat& orientation );
	void UpdateMassPose();
	Vec3 GetCentroidAt( const RigidTransform& pose ) const;

	// Note: With the centroid at a place
	RigidTransform GetPoseAround( const Vec3& centroid, const Quat& orientation ) const;

	// Note: The solver's, which doesn't wake it
	void AddVelocity( const Vec3& linear, const Vec3& angular )
	{
		m_LinearVelocity += linear;
		m_AngularVelocity = HasLockedRotation() ? RemoveLocked( m_AngularVelocity + angular ) : m_AngularVelocity + angular;
	}

	void StartSimulating();
	void GatherForces( float deltaTime );
	void AverageForces( float gatheredTime );
	void ClearForces();

	void StartStep() { m_PrevPose = m_Pose; }
	void UpdateVelocity( const Vec3& gravity, float stepTime );
	void UpdatePose( float stepTime );
	void UpdateOrientation( float stepTime );

	// Note: Still for long enough to sleep
	bool  IsAtRest() const;
	void  FallAsleep();
	void  UpdateStillTime( float stepTime );
	float GetOverallSpeed() const;

	// Note: stepFraction is 0 at the step before the last and 1 at the last one
	void UpdateInterpolatedPose( float stepFraction );

	// Note: After the last step, after the one before, and between both
	RigidTransform m_Pose;
	RigidTransform m_PrevPose;
	RigidTransform m_InterpolatedPose;

	// Note: Its centroid and the axes of its inertia in the world, as the solver asks for them all the time
	RigidTransform m_MassPose;

	// Note: The centroid and the axes are in the body's space
	Vec3 m_Centroid = Vec3::V_Zero;
	Vec3 m_Inertia  = Vec3::V_One;
	Quat m_InertiaAxes;

	bool m_bSimulated = false;

	// Note: How long it and those that touch it have been still
	float m_StillTime = 0.0f;
	bool  m_bAsleep   = false;
	bool  m_bCanSleep = true;

	// Note: Its place in the world's list, for the IslandFinder
	u32 m_IslandIndex = 0;

	Vec3 m_Force;
	Vec3 m_Torque;

	// Note: Each force times how long it pushed, since the last step
	Vec3 m_GatheredForce;
	Vec3 m_GatheredTorque;
};
