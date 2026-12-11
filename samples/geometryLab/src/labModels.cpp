#include "labModels.h"

#include <editor/debugDraw.h>
#include <gfx/model/polygonPrimitives.h>
#include <gfx/model/utils/objFile.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>

#include <math.h>

const char* GetLabModelName( LabModel model )
{
	switch( model )
	{
	case LabModel::Cylinder:
		return "Cylinder";
	case LabModel::Teapot:
		return "Teapot";
	case LabModel::Suzanne:
		return "Suzanne";
	case LabModel::Bunny:
		return "Stanford bunny";
	case LabModel::Dragon:
		return "Stanford dragon";
	case LabModel::Count:
		break;
	}
	return "";
}

const ModelData& GetLabModel( LabModel model )
{
	static ModelData models[static_cast<u32>( LabModel::Count )];
	static bool      bLoaded[static_cast<u32>( LabModel::Count )] = {};

	const u32 index = static_cast<u32>( model );
	if( bLoaded[index] )
		return models[index];

	bLoaded[index]   = true;
	ModelData& data = models[index];
	switch( model )
	{
	case LabModel::Cylinder:
		PolygonPrimitives::MakeCylinder( 0.5f, 1.2f, 12 ).BuildModelData( data );
		return data;
	case LabModel::Teapot:
		ObjFile::Import( SAMPLES_ASSETS_PATH "models/teapot.obj", data );
		break;
	case LabModel::Suzanne:
		ObjFile::Import( SAMPLES_ASSETS_PATH "models/suzanne.obj", data );
		break;
	case LabModel::Bunny:
		ObjFile::Import( SAMPLES_ASSETS_PATH "models/bunny.obj", data );
		break;
	case LabModel::Dragon:
		ObjFile::Import( SAMPLES_ASSETS_PATH "models/dragon.obj", data );
		break;
	case LabModel::Count:
		break;
	}

	const BoundingBox bounds = data.GetBoundingVolume();
	if( bounds.IsEmpty() )
		return data;

	const Vec3  size    = bounds.GetSize();
	const Vec3  center  = bounds.GetCenter();
	const float scale   = 2.0f / Max( size.x, Max( size.y, size.z ) );
	for( Vec3& position : data.positions )
	{
		position = ( position - center ) * Scalar( scale );
	}
	return data;
}

std::vector<Vec3> GetLabModelPoints( const ModelData& model, const Matrix44& matrix )
{
	std::vector<Vec3> points;
	points.reserve( model.positions.size() );
	for( const Vec3& position : model.positions )
	{
		points.push_back( TransformPoint( matrix, position ) );
	}
	return points;
}

void DrawLabModel( const ModelData& model, const std::vector<Vec3>& points, const Color& color, u32 highlighted, const Color& highlight )
{
	const Vec3 light = Normalize( Vec3( 0.3f, 1.0f, 0.5f ) );
	for( u64 i = 0; i + 2 < model.indices.size(); i += 3 )
	{
		const Vec3& a      = points[model.indices[i]];
		const Vec3& b      = points[model.indices[i + 1]];
		const Vec3& c      = points[model.indices[i + 2]];
		const Vec3  normal = NormalizeSafe( Cross( b - a, c - a ), Vec3::V_Up );

		// Note: Lit the same from either side, as the light doesn't care which way the triangle faces
		const float  lit  = 0.35f + 0.65f * fabsf( normal.Dot( light ) );
		const Color& base = i / 3 == highlighted ? highlight : color;
		debugDraw::DrawTriangle( a, b, c, base * lit );
	}
}
