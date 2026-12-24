#include "massProperties.h"

#include <core/math/conversions.h>
#include <core/math/matrix.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/convexHull.h>
#include <core/math/vectorTransforms.h>
#include <core/system/types.h>

namespace
{
// Note: spread is the average, over the mass, of the products of each two coordinates measured from the centroid
MassProperties MakeMassProperties( float volume, const Vec3& centroid, const Matrix33& spread )
{
	Matrix33 axes;
	Vec3     spreads;
	GetEigenDecomposition( spread, axes, spreads );

	MassProperties result;
	result.volume   = volume;
	result.centroid = centroid;
	result.axes     = GetQuatFromMatrix33( axes );
	result.inertia  = Vec3( spreads.y + spreads.z, spreads.x + spreads.z, spreads.x + spreads.y );
	return result;
}
} // namespace

MassProperties GetMassProperties( const std::vector<ConvexHull>& shapes )
{
	// Note: Measured from a corner, as a float would lose the small differences between corners far from the origin
	Vec3 origin = Vec3::V_Zero;
	for( const ConvexHull& shape : shapes )
	{
		origin = shape.IsEmpty() ? origin : shape.GetCorners()[0];
	}

	// Note: Each triangle of the faces makes a tetrahedron with the origin. The integrals of 1, of the coordinates and of their products have
	// known formulas for a tetrahedron, and their sums are those of the whole solid
	double volume         = 0.0;
	double sums[3]        = {};
	double products[3][3] = {};
	for( const ConvexHull& shape : shapes )
	{
		for( u32 face = 0; face < shape.GetMesh().GetFaceCount(); ++face )
		{
			const std::vector<Vec3> points = shape.GetMesh().GetFacePoints( face );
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

	if( volume <= 0.0 )
		return MassProperties();

	const double center[3] = { sums[0] / volume, sums[1] / volume, sums[2] / volume };
	Matrix33     spread;
	for( int row = 0; row < 3; ++row )
	{
		for( int column = 0; column < 3; ++column )
		{
			spread.Set( column, row, static_cast<float>( products[row][column] / volume - center[row] * center[column] ) );
		}
	}

	const Vec3 centroid = origin + Vec3( static_cast<float>( center[0] ), static_cast<float>( center[1] ), static_cast<float>( center[2] ) );
	return MakeMassProperties( static_cast<float>( volume ), centroid, spread );
}

MassProperties CombineMassProperties( const std::vector<MassProperties>& solids )
{
	// Note: A single solid stays as it is, as finding its axes again could change their order
	if( solids.size() == 1 )
		return solids[0];

	float volume = 0.0f;
	Vec3  sum    = Vec3::V_Zero;
	for( const MassProperties& solid : solids )
	{
		volume += solid.volume;
		sum += solid.centroid * Scalar( solid.volume );
	}
	if( volume <= 0.0f )
		return MassProperties();

	const Vec3 centroid = sum * Scalar( 1.0f / volume );
	Matrix33   spread( Vec3::V_Zero, Vec3::V_Zero, Vec3::V_Zero );
	for( const MassProperties& solid : solids )
	{
		// Note: How spread the solid's own mass is along its axes, and how far its center is from the center of all
		const Vec3& inertia     = solid.inertia;
		const Vec3  ownSpread   = Vec3( inertia.y + inertia.z - inertia.x, inertia.x + inertia.z - inertia.y, inertia.x + inertia.y - inertia.z ) * Scalar( 0.5f );
		const Vec3  ownAxes[3]  = { solid.axes.Rotate( Vec3::V_Right ), solid.axes.Rotate( Vec3::V_Up ), solid.axes.Rotate( Vec3::V_Back ) };
		const Vec3  fromCenter  = solid.centroid - centroid;
		const float volumeShare = solid.volume / volume;
		for( int row = 0; row < 3; ++row )
		{
			for( int column = 0; column < 3; ++column )
			{
				float product = fromCenter[row] * fromCenter[column];
				for( int axis = 0; axis < 3; ++axis )
				{
					product += ownSpread[axis] * ownAxes[axis][row] * ownAxes[axis][column];
				}
				spread.Set( column, row, spread.Get( column, row ) + product * volumeShare );
			}
		}
	}
	return MakeMassProperties( volume, centroid, spread );
}

MassProperties GetBoxMassProperties( const Vec3& halfSize )
{
	const Vec3     sq = halfSize * halfSize;
	MassProperties result;
	result.volume  = 8.0f * halfSize.x * halfSize.y * halfSize.z;
	result.inertia = Vec3( sq.y + sq.z, sq.x + sq.z, sq.x + sq.y ) * Scalar( 1.0f / 3.0f );
	return result;
}
