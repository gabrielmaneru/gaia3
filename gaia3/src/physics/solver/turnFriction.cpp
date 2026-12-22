#include "turnFriction.h"

void TurnFriction::Prepare( const SolverBody& first, const SolverBody& second )
{
	m_Axes[0] = ConstraintAxis::MakeTurn( first, second, Vec3::V_Right );
	m_Axes[1] = ConstraintAxis::MakeTurn( first, second, Vec3::V_Up );
	m_Axes[2] = ConstraintAxis::MakeTurn( first, second, Vec3::V_Front );
}

void TurnFriction::WarmStart( SolverBody& first, SolverBody& second, const Vec3& impulse ) const
{
	for( const ConstraintAxis& axis : m_Axes )
	{
		axis.Push( first, second, impulse.Dot( axis.secondTorque ) );
	}
}

void TurnFriction::Solve( SolverBody& first, SolverBody& second, float maxImpulse, Vec3& impulse ) const
{
	// Note: One axis after the other, as a long body that leans turns around the others too
	for( const ConstraintAxis& axis : m_Axes )
	{
		const float push = -axis.GetSpeed( first, second ) * axis.mass;
		axis.Push( first, second, push );
		impulse += axis.secondTorque * Scalar( push );
	}

	// Note: Takes back what is over the limit
	const float length = impulse.Length();
	if( length <= maxImpulse )
		return;

	const Vec3 excess = impulse * Scalar( 1.0f - maxImpulse / length );
	WarmStart( first, second, -excess );
	impulse -= excess;
}
