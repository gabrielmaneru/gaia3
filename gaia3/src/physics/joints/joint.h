#pragma once

#include <core/types.h>
#include <math/rigidTransform.h>
#include <math/vector.h>
#include <physics/solver/constraintAxis.h>

#include <vector>

class RigidBody;

enum class JointType : u8
{
	Ball,
	Hinge,
	Spring
};

// One way in which a joint holds its two bodies, beside keeping their points together
struct JointLimit
{
	// Note: How much the second has to move along the axis to be where it should
	float          distance = 0.0f;
	ConstraintAxis axis;

	// Note: Like the end of a range. It never pulls, and with a negative distance there is room left
	bool bOnlyPushes = false;

	// Note: In radians per second, for one that is a spring by choice. 0 for one that holds as hard as it can
	float frequency = 0.0f;
	float damping   = 0.0f;

	// Note: Instead of looking at the distance, it reaches a speed along the axis with at most that force, or torque for a turn
	bool  bMotor   = false;
	float speed    = 0.0f;
	float maxForce = 0.0f;

	// Note: What it pushed with in the last substep
	float impulse = 0.0f;
};

// Holds two bodies of the PhysicsWorld together, with a class for each way to do it. Each body has a frame, a place and a
// rotation in its space. The joint keeps their places together, unless its class says otherwise, and each class limits how the rotations can differ
class Joint
{
public:
	// Note: A null one is the world, and they can't be the same. Place is where both frames are now, in the world
	Joint( RigidBody* first, RigidBody* second, const RigidTransform& place );
	virtual ~Joint() = default;

	virtual JointType GetType() const = 0;

	// Note: The PhysicsActor that has it removes it when either body goes
	RigidBody* GetFirst() const { return m_First; }
	RigidBody* GetSecond() const { return m_Second; }

	// Note: In its body's space
	const RigidTransform& GetFirstFrame() const { return m_FirstFrame; }
	const RigidTransform& GetSecondFrame() const { return m_SecondFrame; }
	void                  SetFirstFrame( const RigidTransform& frame ) { Change( m_FirstFrame, frame ); }
	void                  SetSecondFrame( const RigidTransform& frame ) { Change( m_SecondFrame, frame ); }

	// Note: The frames in the world, where the bodies are after the last step
	RigidTransform GetFirstPlace() const;
	RigidTransform GetSecondPlace() const;

	// Note: The most torque it holds one from turning against the other with. Without any they swing forever
	float GetFriction() const { return m_Friction; }
	void  SetFriction( float torque ) { Change( m_Friction, torque ); }

	// Note: By default their colliders go through each other
	bool DoBodiesCollide() const { return m_bBodiesCollide; }
	void SetBodiesCollide( bool bCollide ) { Change( m_bBodiesCollide, bCollide ); }

protected:
	// Note: What every setter uses, as its bodies wake when something of it changes. The same value again, like every frame, doesn't
	template <typename TValue>
	void Change( TValue& value, const TValue& newValue )
	{
		if( value != newValue )
		{
			value = newValue;
			WakeBodies();
		}
	}

	// Note: False for one that lets their points come apart
	virtual bool HoldsPoint() const { return true; }

	// Note: The part of its friction that holds every turn alike. One that only turns around an axis has a limit for it instead
	virtual float GetTurnFriction() const { return m_Friction; }

	// Note: Gives each of its limits the axis and the distance for where both bodies are now. They are the ones to make the axes
	// with, as one that never moves is replaced
	virtual void UpdateLimits( const RigidBody& first, const RigidBody& second ) = 0;

	// Note: How far the second is turned around an axis of the frames. Whole turns apart are the same, so it is the one nearest
	// to the middle of the range, or going past half a turn would jump to its other end
	float GetTurnAround( const Vec3& frameAxis, float lowest, float highest ) const;

	// Note: The limits at both ends of a range of angles, none for a whole turn. The axis is in the world
	static void UpdateRange( JointLimit& low, JointLimit& high, const RigidBody& first, const RigidBody& second, const Vec3& axis, float angle, float lowest, float highest );

	// Note: The same ones for as long as it exists, as each one goes on from its last impulse
	std::vector<JointLimit> m_Limits;

private:
	friend class JointConstraintSolver;
	friend class PhysicsActor;

	void WakeBodies();

	RigidBody*     m_First  = nullptr;
	RigidBody*     m_Second = nullptr;
	RigidTransform m_FirstFrame;
	RigidTransform m_SecondFrame;

	float m_Friction = 0.0f;

	// Note: What it pushed and turned the second with in the last substep, and the first the other way
	Vec3 m_PointImpulse;
	Vec3 m_FrictionImpulse;

	bool m_bBodiesCollide = false;
};
