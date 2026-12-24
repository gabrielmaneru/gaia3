#include "boundingBox.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/scaledTransform.h>
#include <core/math/topology/box.h>

#include <cmath>

void BoundingBox::Add( const Vec3& point )
{
	min = Min( min, point );
	max = Max( max, point );
}

void BoundingBox::Add( const BoundingBox& box )
{
	// Note: An empty box has min at the largest float and max at the lowest, so adding it changes nothing
	min = Min( min, box.min );
	max = Max( max, box.max );
}

bool BoundingBox::Contains( const Vec3& point ) const
{
	return point.x >= min.x && point.x <= max.x && point.y >= min.y && point.y <= max.y && point.z >= min.z && point.z <= max.z;
}

Vec3 BoundingBox::GetCenter() const
{
	return IsEmpty() ? Vec3::V_Zero : ( min + max ) * Scalar( 0.5f );
}

Vec3 BoundingBox::GetSize() const
{
	return IsEmpty() ? Vec3::V_Zero : max - min;
}

float BoundingBox::GetRadius() const
{
	return GetSize().Length() * 0.5f;
}

BoundingBox BoundingBox::Grown( float margin ) const
{
	const Vec3 reach = Vec3( Scalar( margin ) );
	return IsEmpty() ? *this : BoundingBox{ min - reach, max + reach };
}

BoundingBox BoundingBox::Transformed( const Matrix44& matrix ) const
{
	BoundingBox transformed;
	if( IsEmpty() )
		return transformed;

	Vec3 vertices[BoxTopology::kVertexCount];
	BoxTopology::GetVertices( min, max, vertices );
	for( const Vec3& vertex : vertices )
	{
		transformed.Add( TransformPoint( matrix, vertex ) );
	}
	return transformed;
}

BoundingBox BoundingBox::Transformed( const RigidTransform& transform ) const
{
	return Transformed( GetMatrix44FromScaledTransform( ScaledTransform( transform ) ) );
}

void BoundingBox2D::Add( const Vec2& point )
{
	min = Min( min, point );
	max = Max( max, point );
}

void BoundingBox2D::Add( const BoundingBox2D& box )
{
	min = Min( min, box.min );
	max = Max( max, box.max );
}

bool BoundingBox2D::Contains( const Vec2& point ) const
{
	return point.x >= min.x && point.x <= max.x && point.y >= min.y && point.y <= max.y;
}

Vec2 BoundingBox2D::GetCenter() const
{
	return IsEmpty() ? Vec2::V_Zero : ( min + max ) * Scalar( 0.5f );
}

Vec2 BoundingBox2D::GetSize() const
{
	return IsEmpty() ? Vec2::V_Zero : max - min;
}
