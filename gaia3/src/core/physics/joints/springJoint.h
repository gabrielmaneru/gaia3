#pragma once

#include <core/physics/joints/joint.h>
#include <core/system/types.h>

#include <float.h>

// Holds a point of each body at some distance, like a suspension or something hanging from a spring. Without a frequency it is a rope, or a
// rod when the shortest and longest lengths are the same
class SpringJoint : public Joint
{
public:
	// Note: The points are in the same space as the place of any joint. The rest length is the distance between them. Unlike with other joints,
	// the bodies collide with each other, as nothing else keeps them apart
	SpringJoint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const Vec3& onFirst, const Vec3& onSecond );

	JointType GetType() const override { return JointType::Spring; }

	// Note: The length at rest, without any weight
	float GetLength() const { return m_Length; }
	void  SetLength( float length );

	// Note: In swings per second, whatever the bodies weigh. A damping of 1 stops without swinging
	float GetFrequency() const { return m_Frequency; }
	float GetDamping() const { return m_Damping; }
	void  SetSpring( float frequency, float damping );

	// Note: The spring stops hard at both lengths
	float GetShortest() const { return m_Shortest; }
	float GetLongest() const { return m_Longest; }
	void  SetRange( float shortest, float longest );

	// Note: Measured now
	float GetDistance() const;

protected:
	bool HoldsPoint() const override { return false; }
	void UpdateLimits( const SolverBody& first, const SolverBody& second ) override;

	// Note: In cyan, always with the same number of coils
	void Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const override;

private:
	// Note: The index of each limit
	static constexpr u32 kSpring     = 0;
	static constexpr u32 kShortest   = 1;
	static constexpr u32 kLongest    = 2;
	static constexpr u32 kLimitCount = 3;

	float m_Length    = 0.0f;
	float m_Frequency = 1.0f;
	float m_Damping   = 0.2f;
	float m_Shortest  = 0.0f;
	float m_Longest   = FLT_MAX;
};
