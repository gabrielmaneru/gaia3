#pragma once

#include <core/types.h>
#include <math/rigidTransform.h>

enum class BodyType : u8
{
	Static,    // Never moves
	Kinematic, // Moves at its velocity, and nothing pushes it
	Dynamic    // Moved by gravity, forces and impulses
};

// A solid that moves and turns around its center of mass, with the axes its inertia is measured in
class RigidBody
{
public:
	virtual ~RigidBody() = default;

	BodyType GetType() const { return m_Type; }
	void     SetType( BodyType type ) { m_Type = type; }

	// Note: Of mass, in the world
	Vec3 GetCenter() const { return m_Pose.position; }
	Quat GetOrientation() const { return m_Pose.rotation; }

	// Note: Where to draw it, between its last two steps, see PhysicsWorld::Update
	const RigidTransform& GetInterpolatedPose() const { return m_InterpolatedPose; }

	// Note: Sets the interpolated pose. The body stays ahead of it by as much as it was
	void Place( const RigidTransform& pose );

	// Note: Radians per second around the angular velocity's direction
	Vec3 GetLinearVelocity() const { return m_LinearVelocity; }
	Vec3 GetAngularVelocity() const { return m_AngularVelocity; }
	void SetLinearVelocity( const Vec3& velocity ) { m_LinearVelocity = velocity; }
	void SetAngularVelocity( const Vec3& velocity ) { m_AngularVelocity = velocity; }

	// Note: How fast the point of the body at a place in the world moves
	Vec3 GetVelocityAt( const Vec3& point ) const;

	// Note: Asserts they are above 0. The inertia is around the body's own axes, see ColliderShape::GetInertia
	void  SetMassAndInertia( float mass, const Vec3& inertia );
	float GetMass() const { return m_Mass; }
	Vec3  GetInertia() const { return m_Inertia; }

	// Note: 0 unless Dynamic, as if the others had endless mass
	float GetInverseMass() const;
	Vec3  ApplyInverseInertia( const Vec3& angularMomentum ) const;

	// Note: Call them every frame they push. They act for that frame's time, whatever steps it takes
	void AddForce( const Vec3& force ) { m_Force += force; }
	void AddForceAt( const Vec3& force, const Vec3& point );
	void AddTorque( const Vec3& torque ) { m_Torque += torque; }

	// Note: Changes the velocity at once, like a hit
	void ApplyImpulse( const Vec3& impulse );
	void ApplyImpulseAt( const Vec3& impulse, const Vec3& point );

protected:
	// Note: Called by the PhysicsWorld at most once a frame, after all its steps
	virtual void OnInterpolatedPoseChanged() {}

	BodyType m_Type = BodyType::Dynamic;
	float    m_Mass = 1.0f;
	Vec3     m_LinearVelocity;
	Vec3     m_AngularVelocity;

private:
	friend class PhysicsWorld;
	friend class Solver;

	void GatherForces( float deltaTime );
	void AverageForces( float gatheredTime );
	void ClearForces();

	void StartStep() { m_PrevPose = m_Pose; }
	void UpdateVelocity( const Vec3& gravity, float stepTime );
	void UpdatePose( float stepTime );

	// Note: stepFraction is 0 at the step before the last and 1 at the last one
	void UpdateInterpolatedPose( float stepFraction );

	// Note: Of its center of mass and axes. After the last step, after the one before, and between both
	RigidTransform m_Pose;
	RigidTransform m_PrevPose;
	RigidTransform m_InterpolatedPose;

	Vec3 m_Inertia = Vec3::V_One;

	Vec3 m_Force;
	Vec3 m_Torque;

	// Note: Each force times how long it pushed, since the last step
	Vec3 m_GatheredForce;
	Vec3 m_GatheredTorque;
};
