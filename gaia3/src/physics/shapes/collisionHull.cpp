#include "collisionHull.h"

#include <math/matrixTransforms.h>

CollisionHull::CollisionHull( const ConvexHull& hull, const Vec3& scale )
    : m_Hull( hull.Transformed( MakeScale( scale ) ) ), m_Mass( ::GetMassProperties( { m_Hull } ) )
{
}
