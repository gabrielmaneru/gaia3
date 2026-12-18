#include "massProperties.h"

#include <core/types.h>
#include <math/conversions.h>
#include <math/matrix.h>
#include <math/matrixTransforms.h>
#include <math/shapes/convexHull.h>
#include <math/vectorTransforms.h>

MassProperties GetMassProperties( const std::vector<ConvexHull>& pieces )
{
	// Note: From a corner, as a float loses the small differences between corners far from the origin
	Vec3 origin = Vec3::V_Zero;
	for( const ConvexHull& piece : pieces )
	{
		origin = piece.IsEmpty() ? origin : piece.GetCorners()[0];
	}

	// Note: A tetrahedron from there to each triangle of the faces. The integrals over each one of 1, of a position's
	// coordinates and of their products are known, and their sums are the solid's
	double volume         = 0.0;
	double sums[3]        = {};
	double products[3][3] = {};
	for( const ConvexHull& piece : pieces )
	{
		for( u32 face = 0; face < piece.GetMesh().GetFaceCount(); ++face )
		{
			const std::vector<Vec3> points = piece.GetMesh().GetFacePoints( face );
			for( u64 i = 1; i + 1 < points.size(); ++i )
			{
				const Vec3   corners[3]  = { points[0] - origin, points[i] - origin, points[i + 1] - origin };
				const Vec3   total       = corners[0] + corners[1] + corners[2];
				const double determinant = Dot( corners[0], Cross( corners[1], corners[2] ) );
				volume += determinant / 6.0;
				for( int row = 0; row < 3; ++row )
				{
					sums[row] += determinant * total[row] / 24.0;
					for( int column = 0; column < 3; ++column )
					{
						double product = static_cast<double>( total[row] ) * total[column];
						for( const Vec3& corner : corners )
						{
							product += static_cast<double>( corner[row] ) * corner[column];
						}
						products[row][column] += determinant * product / 120.0;
					}
				}
			}
		}
	}

	MassProperties result;
	if( volume <= 0.0 )
		return result;

	// Note: How far from the center the mass is along each axis, and for every two
	const double center[3] = { sums[0] / volume, sums[1] / volume, sums[2] / volume };
	Matrix33     spread;
	for( int row = 0; row < 3; ++row )
	{
		for( int column = 0; column < 3; ++column )
		{
			spread.Set( column, row, static_cast<float>( products[row][column] / volume - center[row] * center[column] ) );
		}
	}

	Matrix33 axes;
	Vec3     spreads;
	GetEigenDecomposition( spread, axes, spreads );

	result.volume   = static_cast<float>( volume );
	result.centroid = origin + Vec3( static_cast<float>( center[0] ), static_cast<float>( center[1] ), static_cast<float>( center[2] ) );
	result.axes     = GetQuatFromMatrix33( axes );
	result.inertia  = Vec3( spreads.y + spreads.z, spreads.x + spreads.z, spreads.x + spreads.y );
	return result;
}

MassProperties GetBoxMassProperties( const Vec3& halfSize )
{
	const Vec3     sq = halfSize * halfSize;
	MassProperties result;
	result.volume  = 8.0f * halfSize.x * halfSize.y * halfSize.z;
	result.inertia = Vec3( sq.y + sq.z, sq.x + sq.z, sq.x + sq.y ) * Scalar( 1.0f / 3.0f );
	return result;
}
