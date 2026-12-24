#include "pointHold.h"

#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/physics/solver/constraintSpring.h>
#include <core/physics/solver/solverBody.h>

void PointHold::Prepare( const SolverBody& first, const SolverBody& second, const Vec3& fromFirst, const Vec3& fromSecond, const Vec3& stretch )
{
	// Note: Both bodies are pushed at the same place, even when their points are apart. Otherwise the push itself would turn them
	const Vec3 middleFromFirst  = fromFirst + stretch * Scalar( 0.5f );
	const Vec3 middleFromSecond = fromSecond - stretch * Scalar( 0.5f );
	m_Axes[0]                   = ConstraintAxis( first, second, middleFromFirst, middleFromSecond, Vec3::V_Right );
	m_Axes[1]                   = ConstraintAxis( first, second, middleFromFirst, middleFromSecond, Vec3::V_Up );
	m_Axes[2]                   = ConstraintAxis( first, second, middleFromFirst, middleFromSecond, Vec3::V_Back );
	m_Stretch                   = stretch;

	// Note: How much an impulse of 1 along each axis changes the speed along each axis. It is relative to the mass, or the matrix of a heavy body
	// would be too close to zero
	const float inverseMass = first.GetInverseMass() + second.GetInverseMass();
	Matrix33    changes;
	for( int i = 0; i < 3; ++i )
	{
		for( int j = 0; j < 3; ++j )
		{
			const float byTurning = m_Axes[j].firstTorque.Dot( m_Axes[i].firstTurn ) + m_Axes[j].secondTorque.Dot( m_Axes[i].secondTurn );
			changes[i][j]         = ( i == j ? 1.0f : 0.0f ) + byTurning / inverseMass;
		}
	}
	m_Mass = Inverse( changes ) * Scalar( 1.0f / inverseMass );
}

void PointHold::WarmStart( SolverBody& first, SolverBody& second, const Vec3& impulse ) const
{
	for( const ConstraintAxis& axis : m_Axes )
	{
		axis.Push( first, second, impulse.Dot( axis.direction ) );
	}
}

void PointHold::Solve( SolverBody& first, SolverBody& second, const Vec3& speed, const ConstraintSpring& spring, Vec3& impulse ) const
{
	const Vec3 current( m_Axes[0].GetSpeed( first, second ), m_Axes[1].GetSpeed( first, second ), m_Axes[2].GetSpeed( first, second ) );
	const Vec3 change = m_Mass * ( speed - current ) * Scalar( spring.stiffness ) - impulse * Scalar( spring.give );
	WarmStart( first, second, change );
	impulse += change;
}
