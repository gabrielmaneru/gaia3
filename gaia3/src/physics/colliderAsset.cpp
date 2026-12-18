#include "colliderAsset.h"

#include <core/log.h>
#include <math/mathHelpers.h>

#include <json/json.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <math.h>
#include <utility>

RTTI_DEFINE_RESOURCE( ColliderAsset,
                      RTTI_RESOURCE_FOLDER( "colliders" ),
                      RTTI_RESOURCE_EXTENSIONS( ".collider" ) )

namespace
{
constexpr u32 kVersion = 1;

Json::Value MakeArray( const std::vector<Vec3>& points )
{
	Json::Value array( Json::arrayValue );
	for( const Vec3& point : points )
	{
		Json::Value& coordinates = array.append( Json::Value( Json::arrayValue ) );
		for( int axis = 0; axis < 3; ++axis )
		{
			coordinates.append( point[axis] );
		}
	}
	return array;
}

bool ReadPoints( const Json::Value& array, std::vector<Vec3>& outPoints )
{
	if( !array.isArray() )
		return false;

	for( const Json::Value& coordinates : array )
	{
		if( !coordinates.isArray() || coordinates.size() != 3 || !coordinates[0].isNumeric() || !coordinates[1].isNumeric() || !coordinates[2].isNumeric() )
			return false;

		outPoints.push_back( Vec3( coordinates[0].asFloat(), coordinates[1].asFloat(), coordinates[2].asFloat() ) );
	}
	return true;
}

bool ReadFaces( const Json::Value& array, std::vector<std::vector<u32>>& outFaces )
{
	if( !array.isArray() )
		return false;

	for( const Json::Value& face : array )
	{
		if( !face.isArray() )
			return false;

		std::vector<u32>& corners = outFaces.emplace_back();
		for( const Json::Value& corner : face )
		{
			if( !corner.isUInt() )
				return false;

			corners.push_back( corner.asUInt() );
		}
	}
	return true;
}

Json::Value MakePiece( const ColliderPiece& piece )
{
	Json::Value faces( Json::arrayValue );
	for( u32 face = 0; face < piece.hull.GetMesh().GetFaceCount(); ++face )
	{
		Json::Value& corners = faces.append( Json::Value( Json::arrayValue ) );
		for( const u32 corner : piece.hull.GetMesh().GetFaceCorners( face ) )
		{
			corners.append( corner );
		}
	}

	Json::Value cuts( Json::arrayValue );
	for( const ColliderCut& cut : piece.settings.cuts )
	{
		Json::Value& value = cuts.append( Json::Value( Json::objectValue ) );
		value["side"]      = cut.side;
		value["depth"]     = cut.depth;
	}

	Json::Value meshes( Json::arrayValue );
	for( const std::string& mesh : piece.settings.meshes )
	{
		meshes.append( mesh );
	}

	Json::Value planes( Json::arrayValue );
	for( const Plane& plane : piece.settings.planes )
	{
		Json::Value& value = planes.append( MakeArray( { plane.normal } )[0] );
		value.append( plane.distance );
	}

	Json::Value value( Json::objectValue );
	value["corners"]    = MakeArray( piece.hull.GetCorners() );
	value["faces"]      = std::move( faces );
	value["maxCorners"] = piece.settings.maxCorners;
	value["fit"]        = piece.settings.fit;
	value["pinned"]     = MakeArray( piece.settings.pinned );
	value["cuts"]       = std::move( cuts );
	value["meshes"]     = std::move( meshes );
	value["planes"]     = std::move( planes );
	value["density"]    = piece.density;
	if( piece.flags.has_value() )
	{
		rtti::Serialize( *piece.flags, value["flags"] );
	}
	return value;
}

// Note: A normal and its distance each
bool ReadPlanes( const Json::Value& array, std::vector<Plane>& outPlanes )
{
	if( !array.isArray() )
		return false;

	for( const Json::Value& value : array )
	{
		if( !value.isArray() || value.size() != 4 || !value[0].isNumeric() || !value[1].isNumeric() || !value[2].isNumeric() || !value[3].isNumeric() )
			return false;

		const Vec3 normal( value[0].asFloat(), value[1].asFloat(), value[2].asFloat() );
		if( fabsf( normal.Length() - 1.0f ) > 1e-3f )
			return false;

		// Note: As it was written, as making its length 1 again could change it a little
		Plane& plane   = outPlanes.emplace_back();
		plane.normal   = normal;
		plane.distance = value[3].asFloat();
	}
	return true;
}

// Note: Without its settings, as from another program, it keeps the default ones
bool ReadSettings( const Json::Value& value, ColliderSettings& outSettings )
{
	const Json::Value& maxCorners = value["maxCorners"];
	const Json::Value& fit        = value["fit"];
	const Json::Value& pinned     = value["pinned"];
	const Json::Value& cuts       = value["cuts"];
	const Json::Value& meshes     = value["meshes"];
	const Json::Value& planes     = value["planes"];
	if( !maxCorners.isNull() && !maxCorners.isUInt() )
		return false;
	if( !fit.isNull() && !fit.isNumeric() )
		return false;
	if( !pinned.isNull() && !ReadPoints( pinned, outSettings.pinned ) )
		return false;
	if( !cuts.isNull() && !cuts.isArray() )
		return false;
	if( !meshes.isNull() && !meshes.isArray() )
		return false;
	if( !planes.isNull() && !ReadPlanes( planes, outSettings.planes ) )
		return false;

	outSettings.maxCorners = maxCorners.isNull() ? outSettings.maxCorners : maxCorners.asUInt();
	outSettings.fit        = fit.isNull() ? outSettings.fit : Clamp( fit.asFloat(), 0.0f, 1.0f );
	for( const Json::Value& cut : cuts )
	{
		if( !cut.isObject() || !cut["side"].isUInt() || cut["side"].asUInt() >= ColliderCut::kSideCount || !cut["depth"].isNumeric() )
			return false;

		outSettings.cuts.push_back( ColliderCut{ cut["side"].asUInt(), cut["depth"].asFloat() } );
	}
	for( const Json::Value& mesh : meshes )
	{
		if( !mesh.isString() )
			return false;

		outSettings.meshes.push_back( mesh.asString() );
	}
	return true;
}

// Note: Both can be missing
bool ReadPhysics( const Json::Value& value, ColliderPiece& outPiece )
{
	const Json::Value& density = value["density"];
	const Json::Value& flags   = value["flags"];
	if( !density.isNull() && ( !density.isNumeric() || density.asFloat() < 0.0f ) )
		return false;

	outPiece.density = density.isNull() ? outPiece.density : density.asFloat();
	return flags.isNull() || ( flags.isObject() && rtti::Deserialize( outPiece.flags.emplace(), flags ) );
}

bool ReadPiece( const Json::Value& value, ColliderPiece& outPiece )
{
	std::vector<Vec3>             corners;
	std::vector<std::vector<u32>> faces;
	if( !value.isObject() || !ReadPoints( value["corners"], corners ) || !ReadFaces( value["faces"], faces ) )
		return false;

	outPiece.hull = ConvexHull::FromFaces( std::move( corners ), faces );
	return !outPiece.hull.IsEmpty() && ReadSettings( value, outPiece.settings ) && ReadPhysics( value, outPiece );
}
} // namespace

ColliderAsset::ColliderAsset( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

bool ColliderAsset::ReadText( const std::string& text, std::vector<ColliderPiece>& outPieces )
{
	Json::Value                    json;
	Json::CharReaderBuilder        builder;
	const unique<Json::CharReader> reader( builder.newCharReader() );
	if( !reader->parse( text.data(), text.data() + text.size(), &json, nullptr ) || !json.isObject() )
		return false;

	const Json::Value& piecesJson = json["pieces"];
	if( !json["version"].isUInt() || json["version"].asUInt() > kVersion || !piecesJson.isArray() || piecesJson.empty() )
		return false;

	std::vector<ColliderPiece> pieces;
	for( const Json::Value& pieceJson : piecesJson )
	{
		if( !ReadPiece( pieceJson, pieces.emplace_back() ) )
			return false;
	}
	outPieces = std::move( pieces );
	return true;
}

std::string ColliderAsset::WriteText( const std::vector<ColliderPiece>& pieces )
{
	Json::Value piecesJson( Json::arrayValue );
	for( const ColliderPiece& piece : pieces )
	{
		piecesJson.append( MakePiece( piece ) );
	}

	Json::Value json( Json::objectValue );
	json["version"] = kVersion;
	json["pieces"]  = std::move( piecesJson );

	// Note: Enough digits for a float to come back the same
	Json::StreamWriterBuilder builder;
	builder["indentation"] = "\t";
	builder["precision"]   = 9;
	return Json::writeString( builder, json ) + "\n";
}

bool ColliderAsset::ReadFile( std::string_view path, std::vector<ColliderPiece>& outPieces )
{
	std::ifstream file( std::filesystem::path( path ), std::ios::binary );
	return file.is_open() && ReadText( std::string( std::istreambuf_iterator<char>( file ), {} ), outPieces );
}

bool ColliderAsset::WriteFile( std::string_view path, const std::vector<ColliderPiece>& pieces )
{
	const std::filesystem::path filePath( path );
	std::error_code             error;
	std::filesystem::create_directories( filePath.parent_path(), error );

	std::ofstream file( filePath, std::ios::binary );
	file << WriteText( pieces );
	return file.good();
}

bool ColliderAsset::LoadInternal()
{
	if( !ReadFile( GetPath(), m_Pieces ) )
	{
		GAIA_ERROR( "ColliderAsset {}: {} isn't a valid collider", GetName(), GetPath() );
		return false;
	}
	return true;
}

bool ColliderAsset::UnloadInternal()
{
	m_Pieces.clear();
	return true;
}

bool ColliderAsset::SaveAsInternal( std::string_view path )
{
	if( !WriteFile( path, m_Pieces ) )
	{
		GAIA_ERROR( "ColliderAsset {}: failed to write {}", GetName(), path );
		return false;
	}
	return true;
}
