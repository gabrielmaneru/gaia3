#include "ray.h"

#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>

Ray::Ray( const Vec3& _origin, const Vec3& _direction )
    : origin( _origin ), direction( Normalize( _direction ) )
{
}

Ray Ray::Transformed( const Matrix44& matrix ) const
{
	return Ray( TransformPoint( matrix, origin ), TransformDirection( matrix, direction ) );
}

Ray Ray::Transformed( const RigidTransform& transform ) const
{
	return Ray( TransformPoint( transform, origin ), TransformDirection( transform, direction ) );
}
