#include "collisionHull.h"

#include <math/conversions.h>
#include <math/matrixTransforms.h>

CollisionHull::CollisionHull( const ConvexHull& hull, const Vec3& scale )
{
	const ConvexHull scaled = hull.Transformed( MakeScale( scale ) );
	m_Mass                  = GetMassProperties( { scaled } );

	const RigidTransform toMass = Inverse( RigidTransform( m_Mass.center, m_Mass.axes ) );
	m_Hull                      = scaled.Transformed( GetMatrix44FromScaledTransform( ScaledTransform( toMass ) ) );
}
