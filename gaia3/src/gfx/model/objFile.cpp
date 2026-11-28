#include "objFile.h"

#include <core/log.h>

#include <cctype>
#include <charconv>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace
{
bool ParseVec2( std::istringstream& stream, Vec2& outValue )
{
	if( !( stream >> outValue.x ) )
		return false;

	// The second coordinate of a "vt" line is optional.
	if( !( stream >> outValue.y ) )
		outValue.y = 0.0f;

	return true;
}

bool ParseVec3( std::istringstream& stream, Vec3& outValue )
{
	if( !( stream >> outValue.x ) )
		return false;

	if( !( stream >> outValue.y ) )
		return false;

	if( !( stream >> outValue.z ) )
		return false;

	return true;
}

// Note: A face corner like "3", "3/1", "3//2" or "3/1/2", its 1-based indices turned 0-based
bool ParseCorner( std::string_view token, u64 positionCount, u64 uvCount, u64 normalCount, PolygonCorner& outCorner )
{
	auto resolveIndex = []( std::string_view text, u64 count, u32& outIndex ) -> bool {
		const char* begin = text.data();
		const char* end   = text.data() + text.size();

		int index = 0;

		const auto [parsedEnd, errorCode] = std::from_chars( begin, end, index );
		if( errorCode != std::errc() || parsedEnd != end || index < 1 )
			return false;

		outIndex = static_cast<u32>( index - 1 );
		return outIndex < count;
	};

	const u64 firstSlash = token.find( '/' );
	if( !resolveIndex( token.substr( 0, firstSlash ), positionCount, outCorner.position ) )
		return false;
	if( firstSlash == std::string_view::npos )
		return true;
	const std::string_view afterPosition = token.substr( firstSlash + 1 );

	const u64              secondSlash = afterPosition.find( '/' );
	const std::string_view uvText      = afterPosition.substr( 0, secondSlash );
	if( !uvText.empty() && !resolveIndex( uvText, uvCount, outCorner.uv ) )
		return false;
	if( secondSlash == std::string_view::npos )
		return true;

	return resolveIndex( afterPosition.substr( secondSlash + 1 ), normalCount, outCorner.normal );
}

// Note: Names can hold spaces, like "g wall left", so they are the whole rest of the line
std::string ReadRestOfLine( std::istringstream& stream )
{
	std::string rest;
	std::getline( stream >> std::ws, rest );

	while( !rest.empty() && std::isspace( static_cast<unsigned char>( rest.back() ) ) )
	{
		rest.pop_back();
	}

	return rest;
}

// Note: The object a face is in and its corners as the file numbers them, before objects get geometries of their own
struct ObjFace
{
	u32         object = 0;
	std::string materialSlot;
	u32         firstCorner = 0;
	u32         cornerCount = 0;
};

u32 FindOrAddObject( std::vector<std::string>& objectNames, const std::string& name )
{
	for( u32 i = 0; i < objectNames.size(); ++i )
	{
		if( objectNames[i] == name )
			return i;
	}

	objectNames.push_back( name );
	return static_cast<u32>( objectNames.size() - 1 );
}

// Note: The file's numbering of one stream turned into one geometry's: the entries the object uses, in file order
template <typename T>
std::vector<u32> TakeUsed( const std::vector<T>& fileValues, const std::vector<bool>& bUsed, std::vector<T>& outValues )
{
	std::vector<u32> localIndex( fileValues.size(), PolygonCorner::kNoIndex );
	for( u64 i = 0; i < fileValues.size(); ++i )
	{
		if( bUsed[i] )
		{
			localIndex[i] = static_cast<u32>( outValues.size() );
			outValues.push_back( fileValues[i] );
		}
	}
	return localIndex;
}

// Note: One object's faces as a geometry of its own, with the positions, UVs and normals it uses
PolygonMesh BuildObjectGeometry( u32 object, const std::vector<ObjFace>& faces, const std::vector<PolygonCorner>& fileCorners, const PolygonMesh& fileStreams )
{
	std::vector<bool> bPositionUsed( fileStreams.positions.size(), false );
	std::vector<bool> bUVUsed( fileStreams.uvs.size(), false );
	std::vector<bool> bNormalUsed( fileStreams.normals.size(), false );
	for( const ObjFace& face : faces )
	{
		if( face.object != object )
			continue;

		for( u32 i = 0; i < face.cornerCount; ++i )
		{
			const PolygonCorner& corner = fileCorners[face.firstCorner + i];
			bPositionUsed[corner.position] = true;
			if( corner.uv != PolygonCorner::kNoIndex )
				bUVUsed[corner.uv] = true;
			if( corner.normal != PolygonCorner::kNoIndex )
				bNormalUsed[corner.normal] = true;
		}
	}

	PolygonMesh            geometry;
	const std::vector<u32> positionIndex = TakeUsed( fileStreams.positions, bPositionUsed, geometry.positions );
	const std::vector<u32> uvIndex       = TakeUsed( fileStreams.uvs, bUVUsed, geometry.uvs );
	const std::vector<u32> normalIndex   = TakeUsed( fileStreams.normals, bNormalUsed, geometry.normals );
	for( const ObjFace& face : faces )
	{
		if( face.object != object )
			continue;

		Polygon polygon;
		polygon.firstCorner  = static_cast<u32>( geometry.corners.size() );
		polygon.cornerCount  = face.cornerCount;
		polygon.materialSlot = face.materialSlot;
		for( u32 i = 0; i < face.cornerCount; ++i )
		{
			const PolygonCorner& corner = fileCorners[face.firstCorner + i];
			PolygonCorner        local;
			local.position = positionIndex[corner.position];
			local.uv       = corner.uv != PolygonCorner::kNoIndex ? uvIndex[corner.uv] : PolygonCorner::kNoIndex;
			local.normal   = corner.normal != PolygonCorner::kNoIndex ? normalIndex[corner.normal] : PolygonCorner::kNoIndex;
			geometry.corners.push_back( local );
		}
		geometry.polygons.push_back( polygon );
	}
	return geometry;
}
// Note: The shortest text that reads back as exactly the same float
void AppendFloat( std::string& text, float value )
{
	char buffer[32];
	const auto [end, errorCode] = std::to_chars( buffer, buffer + sizeof( buffer ), value );
	text.append( buffer, errorCode == std::errc() ? end : buffer );
}

void AppendIndex( std::string& text, u32 index )
{
	// Note: OBJ counts from 1
	text += std::to_string( static_cast<u64>( index ) + 1 );
}

// Note: "v", "v/vt", "v//vn" or "v/vt/vn", whichever the corner has
void AppendCorner( std::string& text, const PolygonCorner& corner )
{
	AppendIndex( text, corner.position );
	if( corner.uv == PolygonCorner::kNoIndex && corner.normal == PolygonCorner::kNoIndex )
		return;

	text += '/';
	if( corner.uv != PolygonCorner::kNoIndex )
	{
		AppendIndex( text, corner.uv );
	}

	if( corner.normal != PolygonCorner::kNoIndex )
	{
		text += '/';
		AppendIndex( text, corner.normal );
	}
}
} // namespace

bool ObjFile::Import( std::string_view path, ModelAsset& outAsset )
{
	outAsset = ModelAsset();

	std::ifstream inputFile{ std::string( path ) };
	if( !inputFile.is_open() )
	{
		GAIA_ERROR( "ObjFile: failed to open {}", path );
		return false;
	}

	// Note: The file numbers its positions, UVs and normals across all objects, the objects get their own afterwards.
	// The current object is looked up on its first face, so object names without faces add no node
	PolygonMesh                fileStreams;
	std::vector<PolygonCorner> fileCorners;
	std::vector<ObjFace>       faces;
	std::vector<std::string>   objectNames;
	std::string                currentObject;
	u32                        currentObjectIndex = 0;
	bool                       bObjectKnown       = false;
	std::string                currentSlot;

	std::string line;
	u64         lineNumber = 0;
	while( std::getline( inputFile, line ) )
	{
		++lineNumber;

		std::istringstream lineStream( line );
		std::string        keyword;
		lineStream >> keyword;

		bool bLineValid = true;
		if( keyword == "v" )
		{
			Vec3 position;
			bLineValid = ParseVec3( lineStream, position );
			fileStreams.positions.push_back( position );
		}
		else if( keyword == "vn" )
		{
			Vec3 normal;
			bLineValid = ParseVec3( lineStream, normal );
			fileStreams.normals.push_back( normal );
		}
		else if( keyword == "vt" )
		{
			Vec2 uv;
			bLineValid = ParseVec2( lineStream, uv );
			fileStreams.uvs.push_back( uv );
		}
		else if( keyword == "usemtl" )
		{
			// Note: A usemtl line without a name goes back to the default material
			currentSlot.clear();
			lineStream >> currentSlot;
		}
		else if( keyword == "o" || keyword == "g" )
		{
			currentObject = ReadRestOfLine( lineStream );
			bObjectKnown  = false;
		}
		else if( keyword == "mtllib" )
		{
			std::string library;
			while( lineStream >> library )
			{
				outAsset.materialLibraries.push_back( library );
			}
		}
		else if( keyword == "f" )
		{
			ObjFace face;
			face.firstCorner = static_cast<u32>( fileCorners.size() );

			std::string token;
			while( bLineValid && lineStream >> token )
			{
				PolygonCorner corner;
				bLineValid = ParseCorner( token, fileStreams.positions.size(), fileStreams.uvs.size(), fileStreams.normals.size(), corner );
				fileCorners.push_back( corner );
			}

			face.cornerCount = static_cast<u32>( fileCorners.size() ) - face.firstCorner;
			bLineValid       = bLineValid && face.cornerCount >= 3;
			if( bLineValid )
			{
				if( !bObjectKnown )
				{
					currentObjectIndex = FindOrAddObject( objectNames, currentObject );
					bObjectKnown       = true;
				}

				face.object       = currentObjectIndex;
				face.materialSlot = currentSlot;
				faces.push_back( face );
			}
		}

		if( !bLineValid )
		{
			GAIA_ERROR( "ObjFile: invalid data at {}:{}", path, lineNumber );
			return false;
		}
	}

	if( faces.empty() )
	{
		GAIA_ERROR( "ObjFile: no faces found in {}", path );
		return false;
	}

	if( fileStreams.normals.empty() )
	{
		GAIA_WARN( "ObjFile: {} has no normals, using zero normals", path );
	}

	// Note: Each object becomes a root node with a geometry of its own, OBJ has no hierarchy
	for( u32 object = 0; object < objectNames.size(); ++object )
	{
		outAsset.AddNode( objectNames[object], BuildObjectGeometry( object, faces, fileCorners, fileStreams ) );
	}
	return true;
}

bool ObjFile::Import( std::string_view path, ModelData& outData )
{
	outData = ModelData();

	ModelAsset asset;
	if( !Import( path, asset ) )
		return false;

	asset.BuildModelData( outData );
	return true;
}

bool ObjFile::Export( std::string_view path, const ModelAsset& asset )
{
	// Note: OBJ has no hierarchy, each node's geometry is written where the node places it, as one object. Nodes without
	// a geometry, like bones, can't be kept
	std::vector<u32>         writtenNodes;
	std::vector<PolygonMesh> placed;
	for( u32 nodeIndex = 0; nodeIndex < asset.nodes.size(); ++nodeIndex )
	{
		const ModelNode& node = asset.nodes[nodeIndex];
		if( node.geometry >= asset.geometries.size() )
			continue;

		PolygonMesh    geometry = asset.geometries[node.geometry];
		const Matrix44 matrix   = asset.GetGeometryMatrix( nodeIndex );
		bool           bMoved   = false;
		for( int column = 0; column < 4; ++column )
		{
			bMoved = bMoved || !( matrix.col[column] == Matrix44::V_Identity.col[column] );
		}
		if( bMoved )
		{
			geometry.Transform( matrix );
		}

		writtenNodes.push_back( nodeIndex );
		placed.push_back( std::move( geometry ) );
	}

	std::string text = "# Written by gaia3\n";

	for( const std::string& library : asset.materialLibraries )
	{
		text += "mtllib " + library + "\n";
	}

	for( const PolygonMesh& geometry : placed )
	{
		for( const Vec3& position : geometry.positions )
		{
			text += "v ";
			AppendFloat( text, position.x );
			text += ' ';
			AppendFloat( text, position.y );
			text += ' ';
			AppendFloat( text, position.z );
			text += '\n';
		}
	}

	for( const PolygonMesh& geometry : placed )
	{
		for( const Vec2& uv : geometry.uvs )
		{
			text += "vt ";
			AppendFloat( text, uv.x );
			text += ' ';
			AppendFloat( text, uv.y );
			text += '\n';
		}
	}

	for( const PolygonMesh& geometry : placed )
	{
		for( const Vec3& normal : geometry.normals )
		{
			text += "vn ";
			AppendFloat( text, normal.x );
			text += ' ';
			AppendFloat( text, normal.y );
			text += ' ';
			AppendFloat( text, normal.z );
			text += '\n';
		}
	}

	// Note: The file numbers its streams across all objects, so each geometry's indices start after the ones before
	// it. The importer starts without a material, so a usemtl line is only needed when the material changes
	std::string currentSlot;
	u32         positionOffset = 0;
	u32         uvOffset       = 0;
	u32         normalOffset   = 0;
	for( u64 i = 0; i < placed.size(); ++i )
	{
		const PolygonMesh& geometry = placed[i];
		text += "o " + asset.nodes[writtenNodes[i]].name + "\n";

		for( const Polygon& polygon : geometry.polygons )
		{
			if( polygon.materialSlot != currentSlot )
			{
				// Note: A usemtl line without a name goes back to the default material
				currentSlot = polygon.materialSlot;
				text += currentSlot.empty() ? std::string( "usemtl\n" ) : "usemtl " + currentSlot + "\n";
			}

			text += 'f';
			for( u32 corner = 0; corner < polygon.cornerCount; ++corner )
			{
				PolygonCorner fileCorner = geometry.corners[polygon.firstCorner + corner];
				fileCorner.position += positionOffset;
				fileCorner.uv     = fileCorner.uv != PolygonCorner::kNoIndex ? fileCorner.uv + uvOffset : PolygonCorner::kNoIndex;
				fileCorner.normal = fileCorner.normal != PolygonCorner::kNoIndex ? fileCorner.normal + normalOffset : PolygonCorner::kNoIndex;
				text += ' ';
				AppendCorner( text, fileCorner );
			}
			text += '\n';
		}

		positionOffset += static_cast<u32>( geometry.positions.size() );
		uvOffset += static_cast<u32>( geometry.uvs.size() );
		normalOffset += static_cast<u32>( geometry.normals.size() );
	}

	std::ofstream file( std::string( path ), std::ios::binary );
	if( !file.is_open() )
	{
		GAIA_ERROR( "ObjFile: failed to open {} for writing", path );
		return false;
	}

	file << text;
	if( !file.good() )
	{
		GAIA_ERROR( "ObjFile: failed to write {}", path );
		return false;
	}

	return true;
}