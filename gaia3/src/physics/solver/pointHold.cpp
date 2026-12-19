#include "pointHold.h"

#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/rigidBody.h>
#include <physics/solver/constraintSpring.h>

void PointHold::Prepare( const RigidBody& first, const RigidBody& second, const Vec3& onFirst, const Vec3& onSecond )
{
	// Note: Both are pushed at the same place even when they are apart, or it would turn them by itself
	const Vec3 middle = Lerp( onFirst, onSecond, 0.5f );
	m_Axes[0]         = ConstraintAxis( first, second, middle, Vec3::V_Right );
	m_Axes[1]         = ConstraintAxis( first, second, middle, Vec3::V_Up );
	m_Axes[2]         = ConstraintAxis( first, second, middle, Vec3::V_Back );
	m_Stretch         = onSecond - onFirst;

	// Note: How much the speed along each axis changes by an impulse of one along each. As a share of the mass, or the matrix of
	// a heavy body would be too close to zero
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

void PointHold::WarmStart( RigidBody& first, RigidBody& second, const Vec3& impulse ) const
{
	for( const ConstraintAxis& axis : m_Axes )
	{
		axis.Push( first, second, impulse.Dot( axis.direction ) );
	}
}

void PointHold::Solve( RigidBody& first, RigidBody& second, const Vec3& speed, const ConstraintSpring& spring, Vec3& impulse ) const
{
	const Vec3 current( m_Axes[0].GetSpeed( first, second ), m_Axes[1].GetSpeed( first, second ), m_Axes[2].GetSpeed( first, second ) );
	const Vec3 change = m_Mass * ( speed - current ) * Scalar( spring.stiffness ) - impulse * Scalar( spring.give );
	WarmStart( first, second, change );
	impulse += change;
}
