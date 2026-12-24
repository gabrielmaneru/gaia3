#include "helpers.h"

Vec3 GetMean( const std::vector<Vec3>& points )
{
	if( points.empty() )
		return Vec3::V_Zero;

	Vec3 mean;
	for( const Vec3& point : points )
	{
		mean += point;
	}
	return mean / Scalar( static_cast<float>( points.size() ) );
}

Matrix33 GetCovariance( const std::vector<Vec3>& points, const Vec3& mean )
{
	// Note: Each column is the sum of the offsets scaled by one of their coordinates
	Matrix33 covariance( Vec3::V_Zero, Vec3::V_Zero, Vec3::V_Zero );
	if( points.empty() )
		return covariance;

	for( const Vec3& point : points )
	{
		const Vec3 offset = point - mean;
		covariance[0] += offset * Scalar( offset.x );
		covariance[1] += offset * Scalar( offset.y );
		covariance[2] += offset * Scalar( offset.z );
	}
	covariance *= Scalar( 1.0f / static_cast<float>( points.size() ) );
	return covariance;
}
