#pragma once

#include <core/math/rigidTransform.h>
#include <core/physics/bodyMass.h>

// What the solver moves of a RigidBody, only during a step, in the space of its island. That is anywhere near it with the world's axes, so
// all is small and as exact wherever the island is. One that is in several islands has one of these in each
class SolverBody
{
public:
	SolverBody() = default;
	SolverBody( const BodyMass& mass, const RigidTransform& pose );

	// Note: The world, for what is locked to it. Its centroid is at the origin of the island
	static SolverBody MakeWorld( const Vec3& origin );

	const RigidTransform& GetPose() const { return m_Pose; }
	const Quat&           GetOrientation() const { return m_Pose.rotation; }
	const Vec3&           GetCentroid() const { return m_CentroidPose.position; }

	// Note: How far a point of the body's space is from its centroid, along the world's axes
	Vec3 GetFromCentroid( const Vec3& point ) const { return m_Pose.rotation.Rotate( point - m_Mass.centroid ); }

	// Note: A Static one has none, even if its body does for when it changes type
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

	// Note: The same for the whole step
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

	// Note: With the centroid at a place
	RigidTransform GetPoseAround( const Vec3& centroid, const Quat& orientation ) const;

	void UpdateOrientation( float stepTime );
	void TurnFreely( const Vec3& angularMomentum, float stepTime );
	void TurnLocked( const Vec3& angularMomentum, float stepTime );

	BodyMass       m_Mass;
	RigidTransform m_Pose;

	// Note: Its centroid and the axes of its inertia, as the solver asks for them all the time
	RigidTransform m_CentroidPose;

	Vec3 m_LinearVelocity;
	Vec3 m_AngularVelocity;
	Vec3 m_Force;
	Vec3 m_Torque;
};
