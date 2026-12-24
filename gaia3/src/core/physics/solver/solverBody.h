#pragma once

#include <core/math/rigidTransform.h>
#include <core/physics/bodyMass.h>

// The solver's copy of a RigidBody during a step, in the space of its island. That space is near the island and has the world's axes, so it
// is as exact anywhere. A body in several islands has a copy in each
class SolverBody
{
public:
	SolverBody() = default;
	SolverBody( const BodyMass& mass, const RigidTransform& pose );

	// Note: The world, for joints that hold something to it. Its centroid is at the island's origin
	static SolverBody MakeWorld( const Vec3& origin );

	const RigidTransform& GetPose() const { return m_Pose; }
	const Quat&           GetOrientation() const { return m_Pose.rotation; }
	const Vec3&           GetCentroid() const { return m_CentroidPose.position; }

	// Note: From the centroid to a point of the body's space, along the world's axes
	Vec3 GetFromCentroid( const Vec3& point ) const { return m_Pose.rotation.Rotate( point - m_Mass.centroid ); }

	// Note: Zero for a Static body, even if its RigidBody keeps one for when its type changes
	const Vec3& GetLinearVelocity() const { return m_LinearVelocity; }
	const Vec3& GetAngularVelocity() const { return m_AngularVelocity; }
	void        SetVelocity( const Vec3& linear, const Vec3& angular )
	{
		m_LinearVelocity  = linear;
		m_AngularVelocity = angular;
	}
	void AddVelocity( const Vec3& linear, const Vec3& angular )
	{
		m_LinearVelocity += linear;
		m_AngularVelocity = m_Mass.HasLockedRotation() ? m_Mass.RemoveLocked( m_AngularVelocity + angular ) : m_AngularVelocity + angular;
	}

	// Note: They stay the same for the whole step
	void SetForces( const Vec3& force, const Vec3& torque )
	{
		m_Force  = force;
		m_Torque = torque;
	}

	float GetInverseMass() const { return m_Mass.GetInverseMass(); }
	Vec3  ApplyInverseInertia( const Vec3& angularMomentum ) const { return m_Mass.ApplyInverseInertia( m_CentroidPose.rotation, angularMomentum ); }

	void UpdateVelocity( const Vec3& gravity, float stepTime );
	void UpdatePose( float stepTime );

private:
	Quat GetInertiaAxes() const { return m_CentroidPose.rotation; }
	void SetOrientation( const Quat& orientation );

	// Note: The body's pose with its centroid at that place
	RigidTransform GetPoseAround( const Vec3& centroid, const Quat& orientation ) const;

	void UpdateOrientation( float stepTime );
	void TurnFreely( const Vec3& angularMomentum, float stepTime );
	void TurnLocked( const Vec3& angularMomentum, float stepTime );

	BodyMass       m_Mass;
	RigidTransform m_Pose;

	// Note: The place of the centroid and the inertia axes, kept because the solver uses them all the time
	RigidTransform m_CentroidPose;

	Vec3 m_LinearVelocity;
	Vec3 m_AngularVelocity;
	Vec3 m_Force;
	Vec3 m_Torque;
};
