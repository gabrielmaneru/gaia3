#include "orientedBoundingBox.h"

#include <core/math/geometry/boundingVolume.h>

void OrientedBoundingBox::Add( const Vec3& point )
{
	points.push_back( point );
}

void OrientedBoundingBox::Add( const OrientedBoundingBox& box )
{
	points.insert( points.end(), box.points.begin(), box.points.end() );
}

OrientedBox OrientedBoundingBox::GetBox() const
{
	return GetBoxPrincipalAxis( points );
}
