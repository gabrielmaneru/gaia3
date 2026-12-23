#include "triangle.h"

#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>

Vec3 Triangle::GetNormal() const
{
	return NormalizeSafe( Cross( b - a, c - a ) );
}

float Triangle::GetArea() const
{
	return Cross( b - a, c - a ).Length() * 0.5f;
}

Triangle Triangle::Transformed( const Matrix44& matrix ) const
{
	return Triangle( TransformPoint( matrix, a ), TransformPoint( matrix, b ), TransformPoint( matrix, c ) );
}

Triangle Triangle::Transformed( const RigidTransform& transform ) const
{
	return Triangle( TransformPoint( transform, a ), TransformPoint( transform, b ), TransformPoint( transform, c ) );
}
