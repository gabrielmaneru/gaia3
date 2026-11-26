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

u32 FindOrAddMesh( std::vector<std::string>& meshNames, const std::string& name )
{
	for( u32 i = 0; i < meshNames.size(); ++i )
	{
		if( meshNames[i] == name )
			return i;
	}

	meshNames.push_back( name );
	return static_cast<u32>( meshNames.size() - 1 );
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

bool ObjFile::Import( std::string_view path, PolygonMesh& outMesh )
{
	outMesh = PolygonMesh();

	std::ifstream inputFile{ std::string( path ) };
	if( !inputFile.is_open() )
	{
		GAIA_ERROR( "ObjFile: failed to open {}", path );
		return false;
	}

	// Note: The current mesh is looked up on its first face, so object names without faces add no mesh
	std::string currentMesh;
	u32         currentMeshIndex = 0;
	bool        bMeshKnown       = false;
	std::string currentSlot;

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
			outMesh.positions.push_back( position );
		}
		else if( keyword == "vn" )
		{
			Vec3 normal;
			bLineValid = ParseVec3( lineStream, normal );
			outMesh.normals.push_back( normal );
		}
		else if( keyword == "vt" )
		{
			Vec2 uv;
			bLineValid = ParseVec2( lineStream, uv );
			outMesh.uvs.push_back( uv );
		}
		else if( keyword == "usemtl" )
		{
			// Note: A usemtl line without a name goes back to the default material
			currentSlot.clear();
			lineStream >> currentSlot;
		}
		else if( keyword == "o" || keyword == "g" )
		{
			currentMesh = ReadRestOfLine( lineStream );
			bMeshKnown  = false;
		}
		else if( keyword == "mtllib" )
		{
			std::string library;
			while( lineStream >> library )
			{
				outMesh.materialLibraries.push_back( library );
			}
		}
		else if( keyword == "f" )
		{
			Polygon polygon;
			polygon.firstCorner = static_cast<u32>( outMesh.corners.size() );

			std::string token;
			while( bLineValid && lineStream >> token )
			{
				PolygonCorner corner;
				bLineValid = ParseCorner( token, outMesh.positions.size(), outMesh.uvs.size(), outMesh.normals.size(), corner );
				outMesh.corners.push_back( corner );
			}

			polygon.cornerCount = static_cast<u32>( outMesh.corners.size() ) - polygon.firstCorner;
			bLineValid          = bLineValid && polygon.cornerCount >= 3;
			if( bLineValid )
			{
				if( !bMeshKnown )
				{
					currentMeshIndex = FindOrAddMesh( outMesh.meshNames, currentMesh );
					bMeshKnown       = true;
				}

				polygon.mesh         = currentMeshIndex;
				polygon.materialSlot = currentSlot;
				outMesh.polygons.push_back( polygon );
			}
		}

		if( !bLineValid )
		{
			GAIA_ERROR( "ObjFile: invalid data at {}:{}", path, lineNumber );
			return false;
		}
	}

	if( outMesh.polygons.empty() )
	{
		GAIA_ERROR( "ObjFile: no faces found in {}", path );
		return false;
	}

	if( outMesh.normals.empty() )
	{
		GAIA_WARN( "ObjFile: {} has no normals, using zero normals", path );
	}

	return true;
}

bool ObjFile::Import( std::string_view path, ModelData& outData )
{
	outData = ModelData();

	PolygonMesh mesh;
	if( !Import( path, mesh ) )
		return false;

	mesh.BuildModelData( outData );
	return true;
}

bool ObjFile::Export( std::string_view path, const PolygonMesh& mesh )
{
	std::string text = "# Written by gaia3\n";

	for( const std::string& library : mesh.materialLibraries )
	{
		text += "mtllib " + library + "\n";
	}

	for( const Vec3& position : mesh.positions )
	{
		text += "v ";
		AppendFloat( text, position.x );
		text += ' ';
		AppendFloat( text, position.y );
		text += ' ';
		AppendFloat( text, position.z );
		text += '\n';
	}

	for( const Vec2& uv : mesh.uvs )
	{
		text += "vt ";
		AppendFloat( text, uv.x );
		text += ' ';
		AppendFloat( text, uv.y );
		text += '\n';
	}

	for( const Vec3& normal : mesh.normals )
	{
		text += "vn ";
		AppendFloat( text, normal.x );
		text += ' ';
		AppendFloat( text, normal.y );
		text += ' ';
		AppendFloat( text, normal.z );
		text += '\n';
	}

	// Note: The importer starts without a material, so a usemtl line is only needed when the material changes
	std::string currentSlot;
	for( u32 meshIndex = 0; meshIndex < mesh.meshNames.size(); ++meshIndex )
	{
		text += "o " + mesh.meshNames[meshIndex] + "\n";

		for( const Polygon& polygon : mesh.polygons )
		{
			if( polygon.mesh != meshIndex )
				continue;

			if( polygon.materialSlot != currentSlot )
			{
				// Note: A usemtl line without a name goes back to the default material
				currentSlot = polygon.materialSlot;
				text += currentSlot.empty() ? std::string( "usemtl\n" ) : "usemtl " + currentSlot + "\n";
			}

			text += 'f';
			for( u32 i = 0; i < polygon.cornerCount; ++i )
			{
				text += ' ';
				AppendCorner( text, mesh.corners[polygon.firstCorner + i] );
			}
			text += '\n';
		}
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
