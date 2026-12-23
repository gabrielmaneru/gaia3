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
// rotation in its space. The joint keeps their places together, unless its class says otherwise, and each class limits how
// the rotations can differ
class Joint
{
public:
	// Note: Each body by its actor and its number there, or a null actor for the world. They can't be the same, nor both the world. Place is
	// where both frames are now, in the space of the first actor, or of the second when the first is the world. For a place in the
	// world, use UnTransform( actor.GetPose(), place )
	Joint( PhysicsActor* first, u32 firstBody, PhysicsActor* second, u32 secondBody, const RigidTransform& place );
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

	// Note: Where the bodies are after the last step
	RigidTransform GetFirstWorldFrame() const;
	RigidTransform GetSecondWorldFrame() const;

	// Note: From the first's place to the second's, along the world's axes. As exact far from the origin
	Vec3 GetStretch() const;

	// Note: The most torque it holds one from turning against the other with. Without any they swing forever
	float GetFriction() const { return m_Friction; }
	void  SetFriction( float torque ) { Change( m_Friction, torque ); }

	// Note: By default their colliders go through each other
	bool DoBodiesCollide() const { return m_bBodiesCollide; }
	void SetBodiesCollide( bool bCollide ) { Change( m_bBodiesCollide, bCollide ); }

	// Note: Over everything, where its bodies are drawn. From the center of each to its point, and in orange what is between both points
	// that it holds together
	void Editor_DebugDraw() const;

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

	// Note: Gives each of its limits the axis and the distance for where both bodies are now, during a step
	virtual void UpdateLimits( const SolverBody& first, const SolverBody& second ) = 0;

	// Note: How each frame is turned with its body
	Quat GetFirstTurn( const SolverBody& first ) const;
	Quat GetSecondTurn( const SolverBody& second ) const;

	// Note: Where the place of each is from its body's centroid, and how far the second's place is from the first's
	Vec3 GetFromFirst( const SolverBody& first ) const;
	Vec3 GetFromSecond( const SolverBody& second ) const;
	Vec3 GetStretch( const SolverBody& first, const SolverBody& second ) const;

	// Note: How far the second frame is turned around an axis of the frames. Whole turns apart are the same, so it is the one nearest
	// to the middle of the range, or going past half a turn would jump to its other end
	static float GetTurnAround( const Quat& firstTurn, const Quat& secondTurn, const Vec3& frameAxis, float lowest, float highest );

	// Note: The limits at both ends of a range of angles, none for a whole turn. The axis is in the world
	static void UpdateRange( JointLimit& low, JointLimit& high, const SolverBody& first, const SolverBody& second, const Vec3& axis, float angle, float lowest, float highest );

	// Note: What its class adds, with both frames where they are drawn
	virtual void Editor_DebugDrawOwn( const RigidTransform& first, const RigidTransform& second ) const {}

	// Note: How far it turns around an axis of the second's frame in pink, with pointer for how it is turned now in yellow. A whole turn
	// has no ends
	static void Editor_DebugDrawRange( const RigidTransform& second, const Vec3& axis, const Vec3& pointer, float angle, float lowest, float highest );

	// Note: The same ones for as long as it exists, as each one goes on from its last impulse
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

	// Note: What it pushed and turned the second with in the last substep, and the first the other way
	Vec3 m_PointImpulse;
	Vec3 m_FrictionImpulse;

	bool m_bBodiesCollide = false;
};
