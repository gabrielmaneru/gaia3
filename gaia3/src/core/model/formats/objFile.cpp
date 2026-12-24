#include "objFile.h"

#include <core/system/log.h>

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

	// Note: The second coordinate of a vt line is optional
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

// Note: The file's indices start at 1, and these at 0
bool ParseVertex( std::string_view token, u64 positionCount, u64 uvCount, u64 normalCount, PolygonVertex& outVertex )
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
	if( !resolveIndex( token.substr( 0, firstSlash ), positionCount, outVertex.position ) )
		return false;
	if( firstSlash == std::string_view::npos )
		return true;
	const std::string_view afterPosition = token.substr( firstSlash + 1 );

	const u64              secondSlash = afterPosition.find( '/' );
	const std::string_view uvText      = afterPosition.substr( 0, secondSlash );
	if( !uvText.empty() && !resolveIndex( uvText, uvCount, outVertex.uv ) )
		return false;
	if( secondSlash == std::string_view::npos )
		return true;

	return resolveIndex( afterPosition.substr( secondSlash + 1 ), normalCount, outVertex.normal );
}

// Note: Names can have spaces, like "g wall left"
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

struct ObjFace
{
	u32         object = 0;
	std::string materialSlot;
	u32         firstVertex = 0;
	u32         vertexCount = 0;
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

template <typename T>
std::vector<u32> TakeUsed( const std::vector<T>& fileValues, const std::vector<bool>& bUsed, std::vector<T>& outValues )
{
	std::vector<u32> localIndex( fileValues.size(), PolygonVertex::kNoIndex );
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

PolygonMesh BuildObjectGeometry( u32 object, const std::vector<ObjFace>& faces, const std::vector<PolygonVertex>& fileVertices, const PolygonMesh& fileStreams )
{
	std::vector<bool> bPositionUsed( fileStreams.positions.size(), false );
	std::vector<bool> bUVUsed( fileStreams.uvs.size(), false );
	std::vector<bool> bNormalUsed( fileStreams.normals.size(), false );
	for( const ObjFace& face : faces )
	{
		if( face.object != object )
			continue;

		for( u32 i = 0; i < face.vertexCount; ++i )
		{
			const PolygonVertex& vertex    = fileVertices[face.firstVertex + i];
			bPositionUsed[vertex.position] = true;
			if( vertex.uv != PolygonVertex::kNoIndex )
				bUVUsed[vertex.uv] = true;
			if( vertex.normal != PolygonVertex::kNoIndex )
				bNormalUsed[vertex.normal] = true;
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
		polygon.firstVertex  = static_cast<u32>( geometry.vertices.size() );
		polygon.vertexCount  = face.vertexCount;
		polygon.materialSlot = face.materialSlot;
		for( u32 i = 0; i < face.vertexCount; ++i )
		{
			const PolygonVertex& vertex = fileVertices[face.firstVertex + i];
			PolygonVertex        local;
			local.position = positionIndex[vertex.position];
			local.uv       = vertex.uv != PolygonVertex::kNoIndex ? uvIndex[vertex.uv] : PolygonVertex::kNoIndex;
			local.normal   = vertex.normal != PolygonVertex::kNoIndex ? normalIndex[vertex.normal] : PolygonVertex::kNoIndex;
			geometry.vertices.push_back( local );
		}
		geometry.polygons.push_back( polygon );
	}
	return geometry;
}
// Note: The shortest text that reads back as the same float
void AppendFloat( std::string& text, float value )
{
	char buffer[32];
	const auto [end, errorCode] = std::to_chars( buffer, buffer + sizeof( buffer ), value );
	text.append( buffer, errorCode == std::errc() ? end : buffer );
}

void AppendIndex( std::string& text, u32 index )
{
	// Note: OBJ indices start at 1
	text += std::to_string( static_cast<u64>( index ) + 1 );
}

void AppendVertex( std::string& text, const PolygonVertex& vertex )
{
	AppendIndex( text, vertex.position );
	if( vertex.uv == PolygonVertex::kNoIndex && vertex.normal == PolygonVertex::kNoIndex )
		return;

	text += '/';
	if( vertex.uv != PolygonVertex::kNoIndex )
	{
		AppendIndex( text, vertex.uv );
	}

	if( vertex.normal != PolygonVertex::kNoIndex )
	{
		text += '/';
		AppendIndex( text, vertex.normal );
	}
}
} // namespace

bool ObjFile::Import( std::string_view path, ModelSource& outSource )
{
	outSource = ModelSource();

	std::ifstream inputFile{ std::string( path ) };
	if( !inputFile.is_open() )
	{
		GAIA_ERROR( "ObjFile: failed to open {}", path );
		return false;
	}

	// Note: Objects without faces don't make a mesh
	PolygonMesh                fileStreams;
	std::vector<PolygonVertex> fileVertices;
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
				outSource.materialLibraries.push_back( library );
			}
		}
		else if( keyword == "f" )
		{
			ObjFace face;
			face.firstVertex = static_cast<u32>( fileVertices.size() );

			std::string token;
			while( bLineValid && lineStream >> token )
			{
				PolygonVertex vertex;
				bLineValid = ParseVertex( token, fileStreams.positions.size(), fileStreams.uvs.size(), fileStreams.normals.size(), vertex );
				fileVertices.push_back( vertex );
			}

			face.vertexCount = static_cast<u32>( fileVertices.size() ) - face.firstVertex;
			bLineValid       = bLineValid && face.vertexCount >= 3;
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

	// Note: OBJ has no hierarchy
	for( u32 object = 0; object < objectNames.size(); ++object )
	{
		outSource.AddMesh( objectNames[object], BuildObjectGeometry( object, faces, fileVertices, fileStreams ) );
	}
	return true;
}

bool ObjFile::Import( std::string_view path, ModelDefinition& outDefinition, ModelDrawData& outDrawData )
{
	outDefinition = ModelDefinition();
	outDrawData   = ModelDrawData();

	ModelSource source;
	if( !Import( path, source ) )
		return false;

	// Note: With several bones it needs a skeleton, as the bodies of a .collider can move them
	source.Build( outDefinition, outDrawData, nullptr, source.GetBoneCount() > 1 );
	return true;
}

bool ObjFile::Export( std::string_view path, const ModelSource& source )
{
	// Note: OBJ has no hierarchy, so each mesh is written where its bone puts it, without the bones
	std::vector<u32>         writtenMeshes;
	std::vector<PolygonMesh> placed;
	for( u32 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
	{
		PolygonMesh    geometry = source.meshes[meshIndex].geometry;
		const Matrix44 matrix   = source.GetMeshMatrix( meshIndex );
		bool           bMoved   = false;
		for( int column = 0; column < 4; ++column )
		{
			bMoved = bMoved || !( matrix.col[column] == Matrix44::V_Identity.col[column] );
		}
		if( bMoved )
		{
			geometry.Transform( matrix );
		}

		writtenMeshes.push_back( meshIndex );
		placed.push_back( std::move( geometry ) );
	}

	std::string text = "# Written by gaia3\n";

	for( const std::string& library : source.materialLibraries )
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

	// Note: The indices count over all the objects of the file. There is no material at the start
	std::string currentSlot;
	u32         positionOffset = 0;
	u32         uvOffset       = 0;
	u32         normalOffset   = 0;
	for( u64 i = 0; i < placed.size(); ++i )
	{
		const PolygonMesh& geometry = placed[i];
		text += "o " + source.meshes[writtenMeshes[i]].name + "\n";

		for( const Polygon& polygon : geometry.polygons )
		{
			if( polygon.materialSlot != currentSlot )
			{
				currentSlot = polygon.materialSlot;
				text += currentSlot.empty() ? std::string( "usemtl\n" ) : "usemtl " + currentSlot + "\n";
			}

			text += 'f';
			for( u32 vertex = 0; vertex < polygon.vertexCount; ++vertex )
			{
				PolygonVertex fileVertex = geometry.vertices[polygon.firstVertex + vertex];
				fileVertex.position += positionOffset;
				fileVertex.uv     = fileVertex.uv != PolygonVertex::kNoIndex ? fileVertex.uv + uvOffset : PolygonVertex::kNoIndex;
				fileVertex.normal = fileVertex.normal != PolygonVertex::kNoIndex ? fileVertex.normal + normalOffset : PolygonVertex::kNoIndex;
				text += ' ';
				AppendVertex( text, fileVertex );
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
