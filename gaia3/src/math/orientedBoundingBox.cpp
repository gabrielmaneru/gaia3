#include "orientedBoundingBox.h"

#include <math/boundingBox.h>
#include <math/matrixTransforms.h>

namespace
{
// Note: The box with these axes around the points, measured from origin along each
OrientedBox MeasureAlong( const std::vector<Vec3>& points, const Matrix33& axes, const Vec3& origin )
{
	const Matrix33 toAxes = Transpose( axes );
	BoundingBox    bounds;
	for( const Vec3& point : points )
	{
		bounds.Add( toAxes * ( point - origin ) );
	}
	return OrientedBox( origin + axes * bounds.GetCenter(), axes, bounds.GetSize() * Scalar( 0.5f ) );
}

float GetVolume( const OrientedBox& box )
{
	return box.halfSize.x * box.halfSize.y * box.halfSize.z;
}

} // namespace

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
	if( IsEmpty() )
		return OrientedBox();

	Vec3 mean;
	for( const Vec3& point : points )
	{
		mean += point;
	}
	mean = mean / Scalar( static_cast<float>( points.size() ) );

	// Note: How the points spread around the mean, each column is the offsets scaled by one of their coordinates
	Matrix33 covariance( Vec3::V_Zero, Vec3::V_Zero, Vec3::V_Zero );
	for( const Vec3& point : points )
	{
		const Vec3 offset = point - mean;
		covariance.col[0] += offset * Scalar( offset.x );
		covariance.col[1] += offset * Scalar( offset.y );
		covariance.col[2] += offset * Scalar( offset.z );
	}
	covariance *= Scalar( 1.0f / static_cast<float>( points.size() ) );

	Matrix33 axes;
	Vec3     spread;
	GetEigenDecomposition( covariance, axes, spread );

	// Note: Equal spreads leave the axes free to turn anywhere between them, so the world's axes may fit better
	OrientedBox box   = MeasureAlong( points, axes, mean );
	OrientedBox world = MeasureAlong( points, Matrix33(), mean );
	if( GetVolume( world ) < GetVolume( box ) )
	{
		box = world;
	}
	SortAxesBySize( box.axes, box.halfSize );
	return box;
}
