#pragma once

#include <core/math/rigidTransform.h>
#include <core/math/vector.h>
#include <core/physics/solver/constraintAxis.h>
#include <core/system/types.h>

#include <vector>

class PhysicsActor;
class RigidBody;
class SolverBody;

enum class JointType : u8
{
	Ball,
	Hinge,
	Spring
};

// One of the ways a joint limits its two bodies, apart from holding their points together
struct JointLimit
{
	// Note: How far the second has to move along the axis to be in its place
	float          distance = 0.0f;
	ConstraintAxis axis;

	// Note: For the end of a range, which pushes back but never pulls. A negative distance is the room left before the end
	bool bOnlyPushes = false;

	// Note: In radians per second, for a limit that acts as a spring. 0 holds as hard as it can
	float frequency = 0.0f;
	float damping   = 0.0f;

	// Note: A motor ignores the distance. It reaches a speed along the axis, with at most this force, or torque when it turns
	bool  bMotor   = false;
	float speed    = 0.0f;
	float maxForce = 0.0f;

	// Note: The impulse of the last substep
	float impulse = 0.0f;
};

// Holds two bodies of a PhysicsWorld together, with a class for each kind of joint. Each body has a frame, which is a place and a rotation
// in its space. The joint keeps the two places together, except for a spring, and each class limits how far the rotations can differ
class Joint
{
public:
	// Note: Each body is an actor and the index of the body in it. A null actor is the world. The bodies can't be the same, nor both the
	// world. place is where the frames are, in the space of the first actor, or of the second when the first is the world. For a place in
	// the world, use UnTransform( actor.GetPose(), place )
	Joint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& place );
	virtual ~Joint() = default;

	virtual JointType GetType() const = 0;

	// Note: When either body is destroyed, the PhysicsActor that owns the joint removes it
	RigidBody* GetFirst() const { return m_First; }
	RigidBody* GetSecond() const { return m_Second; }

	// Note: Each one in the space of its body
	const RigidTransform& GetFirstFrame() const { return m_FirstFrame; }
	const RigidTransform& GetSecondFrame() const { return m_SecondFrame; }
	void                  SetFirstFrame( const RigidTransform& frame ) { Change( m_FirstFrame, frame ); }
	void                  SetSecondFrame( const RigidTransform& frame ) { Change( m_SecondFrame, frame ); }

	// Note: In the world, after the last step
	RigidTransform GetFirstWorldFrame() const;
	RigidTransform GetSecondWorldFrame() const;

	// Note: How far the second's point is from the first's, along the world's axes. It is as exact far from the origin
	Vec3 GetStretch() const;

	// Note: The most torque that slows down how the bodies turn against each other. Without it they swing forever
	float GetFriction() const { return m_Friction; }
	void  SetFriction( float torque ) { Change( m_Friction, torque ); }

	// Note: Whether the two bodies collide with each other, off by default
	bool DoBodiesCollide() const { return m_bBodiesCollide; }
	void SetBodiesCollide( bool bCollide ) { Change( m_bBodiesCollide, bCollide ); }

	// Note: Drawn over everything, with a line from the center of each body to its point. If the points came apart, the gap is in orange
	void Editor_DebugDraw() const;

protected:
	// Note: Every setter uses this, to wake the bodies when the value really changes. So setting the same value every frame does nothing
	template <typename TValue>
	void Change( TValue& value, const TValue& newValue )
	{
		if( value != newValue )
		{
			value = newValue;
			WakeBodies();
		}
	}

	// Note: False for a joint that lets the two points come apart, like a spring
	virtual bool HoldsPoint() const { return true; }

	// Note: The friction around every axis at once. A hinge returns 0, as it has its own limit
	virtual float GetTurnFriction() const { return m_Friction; }

	// Note: Called during a step, to set the axis and the distance of each limit for where the bodies are
	virtual void UpdateLimits( const SolverBody& first, const SolverBody& second ) = 0;

	// Note: The rotation of each frame, turned with its body
	Quat GetFirstTurn( const SolverBody& first ) const;
	Quat GetSecondTurn( const SolverBody& second ) const;

	// Note: How far each point is from its body's centroid, and the second point from the first
	Vec3 GetFromFirst( const SolverBody& first ) const;
	Vec3 GetFromSecond( const SolverBody& second ) const;
	Vec3 GetStretch( const SolverBody& first, const SolverBody& second ) const;

	// Note: The angle of the second frame around an axis of the frames. Angles a whole turn apart are the same, so it gives the one nearest to
	// the middle of the range. Otherwise a turn past half would jump to the other end
	static float GetTurnAround( const Quat& firstTurn, const Quat& secondTurn, const Vec3& frameAxis, float lowest, float highest );

	// Note: Sets the limits at both ends of a range of angles. A range of a whole turn has none. The axis is in the world
	static void UpdateRange( JointLimit& low, JointLimit& high, const SolverBody& first, const SolverBody& second, const Vec3& axis, float angle, float lowest, float highest );

	// Note: What each class adds to the drawing, with the frames where they are drawn
	virtual void Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const {}

	// Note: Draws the range of angles around an axis of the second's frame in pink, and pointer, turned by the current angle, in yellow. A range
	// of a whole turn has no ends
	static void Editor_DebugDrawRange( const RigidTransform& second, const Vec3& axis, const Vec3& pointer, float angle, float lowest, float highest );

	// Note: The limits stay the same objects while the joint exists, as each one starts from its last impulse
	std::vector<JointLimit> m_Limits;

private:
	friend class JointConstraintSolver;
	friend class PhysicsActor;

	static RigidBody* FindBody( PhysicsActor* actor, u32 body );

	void WakeBodies();

	RigidBody*     m_First  = nullptr;
	RigidBody*     m_Second = nullptr;
	RigidTransform m_FirstFrame;
	RigidTransform m_SecondFrame;

	float m_Friction = 0.0f;

	// Note: The impulses on the second body in the last substep. The first body gets the opposite ones
	Vec3 m_PointImpulse;
	Vec3 m_FrictionImpulse;

	bool m_bBodiesCollide = false;
};
