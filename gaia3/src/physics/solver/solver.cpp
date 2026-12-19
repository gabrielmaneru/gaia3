#include "solver.h"

#include <core/log.h>
#include <physics/rigidBody.h>

void Solver::SetSettings( const SolverSettings& settings )
{
	GAIA_ASSERT( settings.substeps > 0 && settings.pushIterations > 0 && settings.relaxIterations > 0 );
	m_Settings = settings;
}

void Solver::Step( const std::vector<RigidBody*>& bodies, const std::vector<Joint*>& joints, std::vector<Contact>& contacts, const Vec3& gravity, float stepTime )
{
	// Note: Before the step's forces, as a bounce goes by the speed of the hit
	const float substepTime = stepTime / static_cast<float>( m_Settings.substeps );
	m_JointConstraintSolver.Prepare( joints, substepTime );
	m_ContactConstraintSolver.Prepare( contacts, substepTime );
	for( u32 i = 0; i < m_Settings.substeps; ++i )
	{
		Substep( bodies, gravity, substepTime );
	}
	m_ContactConstraintSolver.Bounce();
}

// Note: Semi-implicit Euler, bodies move at their new velocity, which keeps energy from growing
void Solver::Substep( const std::vector<RigidBody*>& bodies, const Vec3& gravity, float substepTime )
{
	for( RigidBody* body : bodies )
	{
		body->UpdateVelocity( gravity, substepTime );
	}

	// Note: The joints first in everything, as what comes last holds best, and bodies going into each other is worse than a joint
	// that stretches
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

	for( RigidBody* body : bodies )
	{
		body->UpdatePose( substepTime );
	}

	// Note: Takes back the speed that pushing out gave them, or it would throw them
	for( u32 i = 0; i < m_Settings.relaxIterations; ++i )
	{
		m_JointConstraintSolver.Solve( false );
		m_ContactConstraintSolver.Solve( false );
	}
}
