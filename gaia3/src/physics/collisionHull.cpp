#include "collisionHull.h"

#include <math/conversions.h>
#include <math/matrixTransforms.h>

CollisionHull::CollisionHull( const std::vector<ConvexHull>& pieces, const Vec3& scale )
{
	const Matrix44 toScaled = MakeScale( scale );
	for( const ConvexHull& piece : pieces )
	{
		m_Pieces.push_back( piece.Transformed( toScaled ) );
	}
	m_Mass = GetMassProperties( m_Pieces );

	const RigidTransform toMass = Inverse( RigidTransform( m_Mass.center, m_Mass.axes ) );
	const Matrix44       matrix = GetMatrix44FromScaledTransform( ScaledTransform( toMass ) );
	for( ConvexHull& piece : m_Pieces )
	{
		piece = piece.Transformed( matrix );
		m_Bounds.Add( piece.GetBounds() );
	}
}
