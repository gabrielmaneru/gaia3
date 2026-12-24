#include "solver.h"

#include <core/math/mathHelpers.h>
#include <core/physics/joints/joint.h>
#include <core/physics/physicsActor.h>
#include <core/physics/rigidBody.h>
#include <core/system/log.h>

#include <math.h>

void Solver::SetSettings( const SolverSettings& settings )
{
	GAIA_ASSERT( settings.substeps > 0 && settings.pushIterations > 0 && settings.relaxIterations > 0 );
	m_Settings = settings;
}

void Solver::Step( const std::vector<RigidBody*>& bodies, const std::vector<Contact*>& contacts, const std::vector<Joint*>& joints, const Vec3& gravity, float stepTime )
{
	m_Bodies.clear();
	m_Origin = bodies.front()->GetActor()->GetPose().position;
	m_World  = SolverBody::MakeWorld( m_Origin );
	m_SolverBodies.clear();
	for( RigidBody* body : bodies )
	{
		AddBody( body );
	}
	for( const Contact* contact : contacts )
	{
		AddBody( contact->first );
		AddBody( contact->second );
	}
	for( const Joint* joint : joints )
	{
		AddBody( joint->GetFirst() );
		AddBody( joint->GetSecond() );
	}

	m_Contacts.clear();
	for( Contact* contact : contacts )
	{
		m_Contacts.push_back( { contact, GetBody( contact->first ), GetBody( contact->second ) } );
	}
	m_Joints.clear();
	for( Joint* joint : joints )
	{
		m_Joints.push_back( { joint, GetBody( joint->GetFirst() ), GetBody( joint->GetSecond() ) } );
	}

	// Note: Before adding the step's forces, as a bounce depends on the speed of the hit
	const u32   substeps    = FindSubsteps( stepTime );
	const float substepTime = stepTime / static_cast<float>( substeps );
	m_JointConstraintSolver.Prepare( m_Joints, substepTime );
	m_ContactConstraintSolver.Prepare( m_Contacts, substepTime );
	for( u32 i = 0; i < substeps; ++i )
	{
		Substep( gravity, substepTime );
	}
	m_ContactConstraintSolver.Bounce();
	m_ContactConstraintSolver.StoreImpulses();

	// Note: The bodies of an actor are next to each other, in order
	for( u32 i = 0; i < bodies.size(); i += bodies[i]->GetActor()->GetBodyCount() )
	{
		bodies[i]->GetActor()->TakeFromSolver( &m_SolverBodies[i], m_Origin );
	}
}

u32 Solver::FindSubsteps( float stepTime ) const
{
	if( m_Joints.empty() )
		return m_Settings.substeps;

	// Note: The directions of a joint only change between substeps. If its bodies turn too far in one, the joint speeds them up
	constexpr float kMaxTurn     = 0.4f;
	constexpr float kMaxSubsteps = 32.0f;

	float fastest = 0.0f;
	for( const SolverBody& body : m_SolverBodies )
	{
		fastest = Max( fastest, body.GetAngularVelocity().Length() );
	}
	return Max( m_Settings.substeps, static_cast<u32>( Min( ceilf( fastest * stepTime / kMaxTurn ), kMaxSubsteps ) ) );
}

void Solver::AddBody( RigidBody* body )
{
	if( body == nullptr || HasBody( body ) )
		return;

	body->m_ListIndex = static_cast<u32>( m_Bodies.size() );
	m_Bodies.push_back( body );
	m_SolverBodies.push_back( body->MakeSolverBody( body->GetActor()->GetBodyPoseFrom( body->GetIndex(), m_Origin ) ) );
}

bool Solver::HasBody( const RigidBody* body ) const
{
	return body->m_ListIndex < m_Bodies.size() && m_Bodies[body->m_ListIndex] == body;
}

SolverBody* Solver::GetBody( const RigidBody* body )
{
	return body != nullptr ? &m_SolverBodies[body->m_ListIndex] : &m_World;
}

// Note: Semi-implicit Euler: bodies move with their new velocity, which keeps the energy from growing
void Solver::Substep( const Vec3& gravity, float substepTime )
{
	for( SolverBody& body : m_SolverBodies )
	{
		body.UpdateVelocity( gravity, substepTime );
	}

	// Note: The joints always go before the contacts. What goes last holds best, and overlapping bodies are worse than a stretched joint
	m_JointConstraintSolver.StartSubstep( m_Settings.bWarmStart );
	if( m_Settings.bWarmStart )
	{
		m_ContactConstraintSolver.WarmStart();
	}
	else
	{
		m_ContactConstraintSolver.ClearImpulses();
	}

	for( u32 i = 0; i < m_Settings.pushIterations; ++i )
	{
		m_JointConstraintSolver.Solve( true );
		m_ContactConstraintSolver.Solve( true );
	}

	for( SolverBody& body : m_SolverBodies )
	{
		body.UpdatePose( substepTime );
	}

	// Note: Pushing out of an overlap adds speed. These passes remove it, or the bodies would be thrown
	for( u32 i = 0; i < m_Settings.relaxIterations; ++i )
	{
		m_JointConstraintSolver.Solve( false );
		m_ContactConstraintSolver.Solve( false );
	}
}
