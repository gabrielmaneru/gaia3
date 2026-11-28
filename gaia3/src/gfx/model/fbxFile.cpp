#include "fbxFile.h"

#include <core/log.h>
#include <gfx/model/fbxDocument.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>
#include <math/vectorTransforms.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <unordered_map>
#include <unordered_set>

namespace
{
// Note: FBX names hold the name, a 0 and 1 separator, then the class, like "Body\x00\x01Model"
const std::string kNameSeparator( "\x00\x01", 2 );

std::string GetObjectName( const FbxNode& object )
{
	if( object.properties.size() < 2 )
		return "";

	const std::string& bytes = object.properties[1].bytes;
	return bytes.substr( 0, bytes.find( kNameSeparator ) );
}

i64 GetObjectId( const FbxNode& object )
{
	return object.properties.empty() ? 0 : object.properties[0].integer;
}

// Note: Numbers are doubles, floats or integers depending on who wrote the file
double GetNumber( const FbxProperty& property )
{
	return property.type == FbxProperty::Type::Double || property.type == FbxProperty::Type::Float ? property.number : static_cast<double>( property.integer );
}

const std::string& GetString( const FbxNode& node, std::string_view childName )
{
	static const std::string kNone;
	const FbxNode*           child = node.FindChild( childName );
	return child != nullptr && !child->properties.empty() ? child->properties[0].bytes : kNone;
}

// Note: Property values of an object, from its Properties70 node, or else from the defaults the file's Definitions
// list for its kind of object
class PropertyReader
{
public:
	PropertyReader( const FbxNode& object, const FbxNode* objectTemplate )
	    : m_Object( object.FindChild( "Properties70" ) ), m_Template( objectTemplate )
	{
	}

	// Note: The P node with that name, its values start at its fifth property
	const FbxNode* Find( std::string_view name ) const
	{
		for( const FbxNode* list : { m_Object, m_Template } )
		{
			if( list == nullptr )
				continue;

			for( const FbxNode& entry : list->children )
			{
				if( !entry.properties.empty() && entry.properties[0].bytes == name )
					return &entry;
			}
		}
		return nullptr;
	}

	double GetNumber( std::string_view name, double fallback ) const
	{
		const FbxNode* entry = Find( name );
		return entry != nullptr && entry->properties.size() > 4 ? ::GetNumber( entry->properties[4] ) : fallback;
	}

	Vec3 GetVec3( std::string_view name, const Vec3& fallback ) const
	{
		const FbxNode* entry = Find( name );
		if( entry == nullptr || entry->properties.size() < 7 )
			return fallback;

		return Vec3( static_cast<float>( ::GetNumber( entry->properties[4] ) ), static_cast<float>( ::GetNumber( entry->properties[5] ) ), static_cast<float>( ::GetNumber( entry->properties[6] ) ) );
	}

private:
	const FbxNode* m_Object;
	const FbxNode* m_Template;
};

// Note: The Properties70 of the defaults Definitions gives a kind of object, like "Model", nullptr without
const FbxNode* FindTemplate( const FbxDocument& document, std::string_view objectType )
{
	const FbxNode* definitions = document.FindNode( "Definitions" );
	if( definitions == nullptr )
		return nullptr;

	for( const FbxNode& type : definitions->children )
	{
		if( type.name != "ObjectType" || type.properties.empty() || type.properties[0].bytes != objectType )
			continue;

		const FbxNode* objectTemplate = type.FindChild( "PropertyTemplate" );
		return objectTemplate != nullptr ? objectTemplate->FindChild( "Properties70" ) : nullptr;
	}
	return nullptr;
}

// Note: The value in a column and row, columns are stored one after the other
void SetElement( Matrix44& matrix, int column, int row, float value )
{
	( &matrix.col[column].x )[row] = value;
}

Matrix44 MakeTranslation( const Vec3& offset )
{
	Matrix44 matrix;
	matrix.col[3] = Vec4( offset, 1.0f );
	return matrix;
}

Matrix44 MakeScale( const Vec3& scale )
{
	Matrix44 matrix;
	matrix.col[0].x = scale.x;
	matrix.col[1].y = scale.y;
	matrix.col[2].z = scale.z;
	return matrix;
}

// Note: A turn around one axis, 0 for X, 1 for Y and 2 for Z, in degrees
Matrix44 MakeAxisRotation( int axis, float degrees )
{
	const float c = cosf( ToRadians( degrees ) );
	const float s = sinf( ToRadians( degrees ) );
	Matrix44    matrix;
	const int   a = ( axis + 1 ) % 3;
	const int   b = ( axis + 2 ) % 3;
	SetElement( matrix, a, a, c );
	SetElement( matrix, a, b, s );
	SetElement( matrix, b, a, -s );
	SetElement( matrix, b, b, c );
	return matrix;
}

// Note: FBX's Euler angles in degrees, applied in the order the file names: XYZ turns around X first, so its matrix
// is Z * Y * X. The spheric order is read as XYZ
Matrix44 MakeEulerRotation( const Vec3& degrees, int order )
{
	static constexpr int kAxesByOrder[6][3] = { { 0, 1, 2 }, { 0, 2, 1 }, { 1, 2, 0 }, { 1, 0, 2 }, { 2, 0, 1 }, { 2, 1, 0 } };
	const int*           axes               = kAxesByOrder[order >= 0 && order < 6 ? order : 0];
	const float          angles[3]          = { degrees.x, degrees.y, degrees.z };

	Matrix44 matrix;
	for( int i = 0; i < 3; ++i )
	{
		matrix = MakeAxisRotation( axes[i], angles[axes[i]] ) * matrix;
	}
	return matrix;
}

// Note: Position, rotation and scale of a matrix without shear, a negative determinant flips the X scale
Transform Decompose( const Matrix44& matrix )
{
	Vec3 columns[3] = { Vec3( matrix.col[0] ), Vec3( matrix.col[1] ), Vec3( matrix.col[2] ) };
	Vec3 scale( sqrtf( columns[0].LengthSq() ), sqrtf( columns[1].LengthSq() ), sqrtf( columns[2].LengthSq() ) );
	if( Dot( Cross( columns[0], columns[1] ), columns[2] ) < 0.0f )
	{
		scale.x = -scale.x;
	}

	for( int i = 0; i < 3; ++i )
	{
		const float length = i == 0 ? scale.x : ( i == 1 ? scale.y : scale.z );
		columns[i]         = fabsf( length ) > 1e-20f ? columns[i] * Scalar( 1.0f / length ) : Vec3::V_Zero;
	}

	return Transform( Vec3( matrix.col[3] ), QuatFromMatrix33( Matrix33( columns[0], columns[1], columns[2] ) ).Normalized(), scale );
}

// Note: A model's place inside its parent, FBX's whole formula: translation, rotation offset and pivot, pre-rotation,
// rotation, post-rotation, then scaling offset and pivot and scaling
Matrix44 GetLocalMatrix( const PropertyReader& properties )
{
	const int  order           = static_cast<int>( properties.GetNumber( "RotationOrder", 0.0 ) );
	const Vec3 rotationPivot   = properties.GetVec3( "RotationPivot", Vec3::V_Zero );
	const Vec3 scalingPivot    = properties.GetVec3( "ScalingPivot", Vec3::V_Zero );
	const Vec3 translation     = properties.GetVec3( "Lcl Translation", Vec3::V_Zero );
	const Vec3 rotation        = properties.GetVec3( "Lcl Rotation", Vec3::V_Zero );
	const Vec3 scaling         = properties.GetVec3( "Lcl Scaling", Vec3::V_One );
	const Vec3 preRotation     = properties.GetVec3( "PreRotation", Vec3::V_Zero );
	const Vec3 postRotation    = properties.GetVec3( "PostRotation", Vec3::V_Zero );
	const Vec3 rotationOffset  = properties.GetVec3( "RotationOffset", Vec3::V_Zero );
	const Vec3 scalingOffset   = properties.GetVec3( "ScalingOffset", Vec3::V_Zero );

	// Note: Pre and post rotations always turn in XYZ order
	return MakeTranslation( translation ) * MakeTranslation( rotationOffset ) * MakeTranslation( rotationPivot ) * MakeEulerRotation( preRotation, 0 ) *
	       MakeEulerRotation( rotation, order ) * MakeEulerRotation( postRotation, 0 ).Inverse() * MakeTranslation( -rotationPivot ) *
	       MakeTranslation( scalingOffset ) * MakeTranslation( scalingPivot ) * MakeScale( scaling ) * MakeTranslation( -scalingPivot );
}

Matrix44 GetGeometricMatrix( const PropertyReader& properties )
{
	return MakeTranslation( properties.GetVec3( "GeometricTranslation", Vec3::V_Zero ) ) * MakeEulerRotation( properties.GetVec3( "GeometricRotation", Vec3::V_Zero ), 0 ) *
	       MakeScale( properties.GetVec3( "GeometricScaling", Vec3::V_One ) );
}

// Note: The file's axes and units into the engine's, Y up, Z towards the viewer and metres. Each file axis lands on
// the engine axis it stands for, with its sign, and FBX units are centimetres times UnitScaleFactor
Matrix44 GetFileToModel( const FbxDocument& document )
{
	const FbxNode* settings = document.FindNode( "GlobalSettings" );
	if( settings == nullptr )
		return Matrix44();

	const PropertyReader properties( *settings, nullptr );
	const int            upAxis     = static_cast<int>( properties.GetNumber( "UpAxis", 1.0 ) );
	const int            frontAxis  = static_cast<int>( properties.GetNumber( "FrontAxis", 2.0 ) );
	const int            coordAxis  = static_cast<int>( properties.GetNumber( "CoordAxis", 0.0 ) );
	const float          upSign     = static_cast<float>( properties.GetNumber( "UpAxisSign", 1.0 ) );
	const float          frontSign  = static_cast<float>( properties.GetNumber( "FrontAxisSign", 1.0 ) );
	const float          coordSign  = static_cast<float>( properties.GetNumber( "CoordAxisSign", 1.0 ) );
	const float          metres     = static_cast<float>( properties.GetNumber( "UnitScaleFactor", 1.0 ) ) * 0.01f;
	if( upAxis < 0 || upAxis > 2 || frontAxis < 0 || frontAxis > 2 || coordAxis < 0 || coordAxis > 2 )
		return MakeScale( Vec3( metres, metres, metres ) );

	// Note: Row by row, the engine's X takes the file's coordinate axis, Y its up axis and Z its front axis
	Matrix44 matrix;
	matrix.col[0] = Vec4( 0.0f, 0.0f, 0.0f, 0.0f );
	matrix.col[1] = Vec4( 0.0f, 0.0f, 0.0f, 0.0f );
	matrix.col[2] = Vec4( 0.0f, 0.0f, 0.0f, 0.0f );
	SetElement( matrix, coordAxis, 0, coordSign * metres );
	SetElement( matrix, upAxis, 1, upSign * metres );
	SetElement( matrix, frontAxis, 2, frontSign * metres );
	return matrix;
}

// Note: The file names one layer of a geometry's normals, UVs or materials and how its values map to the polygons
struct LayerMapping
{
	const FbxNode* element   = nullptr;
	std::string    mapping;
	bool           bIndexed  = false;
	const FbxNode* indices   = nullptr;
};

LayerMapping GetLayer( const FbxNode& geometry, std::string_view elementName, std::string_view indexName )
{
	LayerMapping layer;
	layer.element = geometry.FindChild( elementName );
	if( layer.element == nullptr )
		return layer;

	layer.mapping  = GetString( *layer.element, "MappingInformationType" );
	layer.bIndexed = GetString( *layer.element, "ReferenceInformationType" ) == "IndexToDirect";
	layer.indices  = layer.bIndexed ? layer.element->FindChild( indexName ) : nullptr;
	return layer;
}

// Note: Which value of a layer a corner uses, from the corner, its position and its polygon, kNoIndex when the layer
// doesn't say
u32 GetLayerIndex( const LayerMapping& layer, u32 cornerIndex, u32 positionIndex, u32 polygonIndex )
{
	u32 key = cornerIndex;
	if( layer.mapping == "ByVertice" || layer.mapping == "ByVertex" || layer.mapping == "ByControlPoint" )
	{
		key = positionIndex;
	}
	else if( layer.mapping == "ByPolygon" )
	{
		key = polygonIndex;
	}
	else if( layer.mapping == "AllSame" )
	{
		key = 0;
	}

	if( !layer.bIndexed )
		return key;

	if( layer.indices == nullptr || layer.indices->properties.empty() || key >= layer.indices->properties[0].int32s.size() )
		return PolygonCorner::kNoIndex;

	const i32 index = layer.indices->properties[0].int32s[key];
	return index >= 0 ? static_cast<u32>( index ) : PolygonCorner::kNoIndex;
}

const std::vector<double>* GetDoubles( const FbxNode* node, std::string_view childName )
{
	const FbxNode* child = node != nullptr ? node->FindChild( childName ) : nullptr;
	return child != nullptr && !child->properties.empty() ? &child->properties[0].doubles : nullptr;
}

const std::vector<i32>* GetInt32s( const FbxNode* node, std::string_view childName )
{
	const FbxNode* child = node != nullptr ? node->FindChild( childName ) : nullptr;
	return child != nullptr && !child->properties.empty() ? &child->properties[0].int32s : nullptr;
}

// Note: A Mesh geometry's polygons. Positions are the file's control points, a negative index ends a polygon as the
// bits of the last corner flipped. slots names the materials the model's material indices stand for
bool ReadGeometry( const FbxNode& object, const std::vector<std::string>& slots, PolygonMesh& outMesh, std::string& outError )
{
	const std::vector<double>* vertices = GetDoubles( &object, "Vertices" );
	const std::vector<i32>*    indices  = GetInt32s( &object, "PolygonVertexIndex" );
	if( vertices == nullptr || indices == nullptr )
	{
		outError = "it has no vertices or polygons";
		return false;
	}

	for( u64 i = 0; i + 2 < vertices->size(); i += 3 )
	{
		outMesh.positions.push_back( Vec3( static_cast<float>( ( *vertices )[i] ), static_cast<float>( ( *vertices )[i + 1] ), static_cast<float>( ( *vertices )[i + 2] ) ) );
	}

	const LayerMapping         normalLayer   = GetLayer( object, "LayerElementNormal", "NormalsIndex" );
	const LayerMapping         uvLayer       = GetLayer( object, "LayerElementUV", "UVIndex" );
	const LayerMapping         materialLayer = GetLayer( object, "LayerElementMaterial", "" );
	const std::vector<double>* normals       = GetDoubles( normalLayer.element, "Normals" );
	const std::vector<double>* uvs           = GetDoubles( uvLayer.element, "UV" );
	const std::vector<i32>*    materials     = GetInt32s( materialLayer.element, "Materials" );
	if( normals != nullptr )
	{
		for( u64 i = 0; i + 2 < normals->size(); i += 3 )
		{
			outMesh.normals.push_back( Vec3( static_cast<float>( ( *normals )[i] ), static_cast<float>( ( *normals )[i + 1] ), static_cast<float>( ( *normals )[i + 2] ) ) );
		}
	}
	if( uvs != nullptr )
	{
		for( u64 i = 0; i + 1 < uvs->size(); i += 2 )
		{
			outMesh.uvs.push_back( Vec2( static_cast<float>( ( *uvs )[i] ), static_cast<float>( ( *uvs )[i + 1] ) ) );
		}
	}

	Polygon polygon;
	for( u32 cornerIndex = 0; cornerIndex < indices->size(); ++cornerIndex )
	{
		const i32 raw      = ( *indices )[cornerIndex];
		const u32 position = static_cast<u32>( raw < 0 ? ~raw : raw );
		if( position >= outMesh.positions.size() )
		{
			outError = "a polygon uses a vertex it doesn't have";
			return false;
		}

		const u32     polygonIndex = static_cast<u32>( outMesh.polygons.size() );
		PolygonCorner corner;
		corner.position = position;
		corner.normal   = normals != nullptr ? GetLayerIndex( normalLayer, cornerIndex, position, polygonIndex ) : PolygonCorner::kNoIndex;
		corner.uv       = uvs != nullptr ? GetLayerIndex( uvLayer, cornerIndex, position, polygonIndex ) : PolygonCorner::kNoIndex;
		corner.normal   = corner.normal < outMesh.normals.size() ? corner.normal : PolygonCorner::kNoIndex;
		corner.uv       = corner.uv < outMesh.uvs.size() ? corner.uv : PolygonCorner::kNoIndex;
		outMesh.corners.push_back( corner );
		++polygon.cornerCount;

		if( raw < 0 )
		{
			// Note: The material layer's values are the model's material indices, by polygon or the same for all
			const u32 key = materialLayer.mapping == "AllSame" ? 0 : polygonIndex;
			if( materials != nullptr && key < materials->size() && ( *materials )[key] >= 0 && static_cast<u64>( ( *materials )[key] ) < slots.size() )
			{
				polygon.materialSlot = slots[( *materials )[key]];
			}
			else if( !slots.empty() )
			{
				polygon.materialSlot = slots[0];
			}

			if( polygon.cornerCount >= 3 )
			{
				outMesh.polygons.push_back( polygon );
			}
			polygon             = Polygon();
			polygon.firstCorner = static_cast<u32>( outMesh.corners.size() );
		}
	}
	return true;
}

// Note: The file name a texture points at, without its folders, as the project finds textures by name wherever they are
std::string GetTextureFileName( const FbxNode& texture )
{
	std::string path = GetString( texture, "RelativeFilename" );
	if( path.empty() )
	{
		path = GetString( texture, "FileName" );
	}
	const u64 slash = path.find_last_of( "/\\" );
	return slash == std::string::npos ? path : path.substr( slash + 1 );
}

struct Connection
{
	std::string kind;
	i64         child  = 0;
	i64         parent = 0;
	std::string property;
};

std::vector<Connection> ReadConnections( const FbxDocument& document )
{
	std::vector<Connection> connections;
	const FbxNode*          list = document.FindNode( "Connections" );
	if( list == nullptr )
		return connections;

	for( const FbxNode& entry : list->children )
	{
		if( entry.name != "C" || entry.properties.size() < 3 )
			continue;

		Connection connection;
		connection.kind   = entry.properties[0].bytes;
		connection.child  = entry.properties[1].integer;
		connection.parent = entry.properties[2].integer;
		if( entry.properties.size() > 3 )
		{
			connection.property = entry.properties[3].bytes;
		}
		connections.push_back( connection );
	}
	return connections;
}

MaterialData ReadMaterial( const FbxNode& object, const FbxNode* objectTemplate, const std::vector<Connection>& connections, const std::unordered_map<i64, const FbxNode*>& objects )
{
	const PropertyReader properties( object, objectTemplate );
	const i64            id = GetObjectId( object );

	MaterialData material;
	material.name      = GetObjectName( object );
	material.shininess = static_cast<float>( properties.GetNumber( "ShininessExponent", 0.0 ) );

	// Note: Textures connected to a colour replace it
	for( const Connection& connection : connections )
	{
		if( connection.parent != id || connection.kind != "OP" )
			continue;

		const auto textureIt = objects.find( connection.child );
		if( textureIt == objects.end() || textureIt->second->name != "Texture" )
			continue;

		const std::string fileName = GetTextureFileName( *textureIt->second );
		if( connection.property == "DiffuseColor" )
		{
			material.diffuseTexture = fileName;
		}
		else if( connection.property == "TransparentColor" || connection.property == "TransparencyFactor" )
		{
			material.opacityTexture = fileName;
		}
		else if( connection.property == "EmissiveColor" )
		{
			material.emissiveTexture = fileName;
		}
		else if( connection.property == "NormalMap" || connection.property == "Bump" )
		{
			material.normalTexture = fileName;
		}
	}

	const Vec3  diffuse        = material.diffuseTexture.empty() ? properties.GetVec3( "DiffuseColor", Vec3::V_One ) : Vec3::V_One;
	const float diffuseFactor  = static_cast<float>( properties.GetNumber( "DiffuseFactor", 1.0 ) );
	const Vec3  emissive       = material.emissiveTexture.empty() ? properties.GetVec3( "EmissiveColor", Vec3::V_Zero ) : Vec3::V_One;
	const float emissiveFactor = static_cast<float>( properties.GetNumber( "EmissiveFactor", 1.0 ) );
	material.diffuseColor      = Color( diffuse.x * diffuseFactor, diffuse.y * diffuseFactor, diffuse.z * diffuseFactor );
	// Note: No emissive colour at all when the file gives off nothing, so a texture connected later glows as painted
	const Color emissiveColor( emissive.x * emissiveFactor, emissive.y * emissiveFactor, emissive.z * emissiveFactor );
	if( !material.emissiveTexture.empty() || !( emissiveColor == Color::V_Black ) )
	{
		material.emissiveColor = emissiveColor;
	}
	return material;
}
} // namespace

bool FbxFile::Import( std::string_view path, ModelAsset& outAsset )
{
	outAsset = ModelAsset();

	auto document = std::make_shared<FbxDocument>();
	if( !FbxDocument::Read( path, *document ) )
		return false;

	const FbxNode* objectList = document->FindNode( "Objects" );
	if( objectList == nullptr )
	{
		GAIA_ERROR( "FbxFile: {} has no objects", path );
		return false;
	}

	std::unordered_map<i64, const FbxNode*> objects;
	for( const FbxNode& object : objectList->children )
	{
		objects[GetObjectId( object )] = &object;
	}
	const std::vector<Connection> connections      = ReadConnections( *document );
	const FbxNode*                modelTemplate    = FindTemplate( *document, "Model" );
	const FbxNode*                materialTemplate = FindTemplate( *document, "Material" );

	ModelAsset asset;
	asset.fileToModel = GetFileToModel( *document );

	// Note: Every material once, in file order
	for( const FbxNode& object : objectList->children )
	{
		if( object.name == "Material" )
		{
			asset.materials.push_back( ReadMaterial( object, materialTemplate, connections, objects ) );
		}
	}

	// Note: Every model a node, parents found once all are made
	std::unordered_map<i64, u32> nodeOfModel;
	for( const FbxNode& object : objectList->children )
	{
		if( object.name != "Model" )
			continue;

		const PropertyReader properties( object, modelTemplate );
		ModelNode            node;
		node.name              = GetObjectName( object );
		node.sourceId          = GetObjectId( object );
		node.transform         = Decompose( GetLocalMatrix( properties ) );
		node.geometryTransform = Decompose( GetGeometricMatrix( properties ) );
		nodeOfModel[node.sourceId] = static_cast<u32>( asset.nodes.size() );
		asset.nodes.push_back( node );
	}

	// Note: A model's materials are its material connections in order, its geometry's material indices count them
	std::unordered_map<i64, std::vector<std::string>> slotsOfModel;
	std::unordered_map<i64, i64>                      geometryOfModel;
	for( const Connection& connection : connections )
	{
		const auto childIt  = objects.find( connection.child );
		const auto parentIt = nodeOfModel.find( connection.parent );
		if( connection.kind != "OO" || childIt == objects.end() || parentIt == nodeOfModel.end() )
			continue;

		const std::string& kind = childIt->second->name;
		if( kind == "Model" && nodeOfModel.contains( connection.child ) )
		{
			asset.nodes[nodeOfModel[connection.child]].parent = parentIt->second;
		}
		else if( kind == "Material" )
		{
			slotsOfModel[connection.parent].push_back( GetObjectName( *childIt->second ) );
		}
		else if( kind == "Geometry" )
		{
			geometryOfModel[connection.parent] = connection.child;
		}
	}

	for( ModelNode& node : asset.nodes )
	{
		const auto geometryIt = geometryOfModel.find( node.sourceId );
		if( geometryIt == geometryOfModel.end() )
			continue;

		const FbxNode& object = *objects[geometryIt->second];
		if( object.properties.size() < 3 || object.properties[2].bytes != "Mesh" )
			continue;

		PolygonMesh geometry;
		std::string error;
		if( !ReadGeometry( object, slotsOfModel[node.sourceId], geometry, error ) )
		{
			GAIA_ERROR( "FbxFile: {}: the geometry of {} can't be read, {}", path, node.name, error );
			return false;
		}

		node.geometry         = static_cast<u32>( asset.geometries.size() );
		node.sourceGeometryId = geometryIt->second;
		asset.geometries.push_back( std::move( geometry ) );
	}

	if( asset.IsEmpty() )
	{
		GAIA_ERROR( "FbxFile: no polygons found in {}", path );
		return false;
	}

	asset.sourceDocument = std::move( document );
	outAsset             = std::move( asset );
	return true;
}

bool FbxFile::Import( std::string_view path, ModelData& outData )
{
	outData = ModelData();

	ModelAsset asset;
	if( !Import( path, asset ) )
		return false;

	asset.BuildModelData( outData );
	return true;
}

namespace
{
FbxProperty MakeArrayProperty( FbxProperty::Type type )
{
	FbxProperty property;
	property.type = type;
	return property;
}

// Note: The values two array properties hold, whatever their compression
bool HaveSameValues( const FbxProperty& a, const FbxProperty& b )
{
	return a.type == b.type && a.floats == b.floats && a.doubles == b.doubles && a.int64s == b.int64s && a.int32s == b.int32s && a.bools == b.bools;
}

FbxNode& FindOrAddChild( FbxNode& parent, std::string_view name )
{
	if( FbxNode* child = parent.FindChild( name ) )
		return *child;

	FbxNode child;
	child.name = std::string( name );
	parent.children.push_back( std::move( child ) );
	return parent.children.back();
}

// Note: Sets a child node's one array, leaving it as it was when the values are the same, so an unchanged file keeps
// every byte. Large arrays are compressed when the file didn't say
void SetArrayChild( FbxNode& parent, std::string_view name, FbxProperty values )
{
	FbxNode& child = FindOrAddChild( parent, name );
	if( child.properties.size() == 1 && HaveSameValues( child.properties[0], values ) )
		return;

	values.bCompressed = child.properties.size() == 1 ? child.properties[0].bCompressed : values.GetArrayLength() > 16;
	child.properties   = { std::move( values ) };
}

void SetStringChild( FbxNode& parent, std::string_view name, std::string_view value )
{
	FbxNode& child = FindOrAddChild( parent, name );
	if( child.properties.size() == 1 && child.properties[0].bytes == value )
		return;

	child.properties = { FbxProperty::MakeString( value ) };
}

void RemoveChild( FbxNode& parent, std::string_view name )
{
	std::erase_if( parent.children, [name]( const FbxNode& child ) { return child.name == name; } );
}

// Note: A P node of a Properties70 list, the name, type, label and flags, then the values
FbxNode MakeVectorProperty( std::string_view name, const Vec3& value )
{
	FbxNode entry;
	entry.name       = "P";
	entry.properties = { FbxProperty::MakeString( name ), FbxProperty::MakeString( name ), FbxProperty::MakeString( "" ), FbxProperty::MakeString( "A" ),
		                 FbxProperty::MakeDouble( value.x ), FbxProperty::MakeDouble( value.y ), FbxProperty::MakeDouble( value.z ) };
	return entry;
}

// Note: The Euler angles in degrees, turning around X first, that make the rotation
Vec3 GetEulerDegrees( const Quat& rotation )
{
	const Matrix44 matrix = Transform( Vec3::V_Zero, rotation, Vec3::V_One ).ToMatrix44();
	const float    m20    = matrix.col[0].z;
	const float    y      = asinf( Clamp( -m20, -1.0f, 1.0f ) );
	const float    x      = atan2f( matrix.col[1].z, matrix.col[2].z );
	const float    z      = atan2f( matrix.col[0].y, matrix.col[0].x );
	return Vec3( ToDegrees( x ), ToDegrees( y ), ToDegrees( z ) );
}

// Note: Writes a geometry's polygons into a Mesh geometry: control points, corners, edges, and normals and UVs per
// corner, materials per polygon as indices into its model's materials
void WriteGeometry( FbxNode& object, const PolygonMesh& mesh, const std::vector<i32>& materialIndices )
{
	FbxProperty vertices = MakeArrayProperty( FbxProperty::Type::DoubleArray );
	for( const Vec3& position : mesh.positions )
	{
		vertices.doubles.insert( vertices.doubles.end(), { position.x, position.y, position.z } );
	}

	// Note: The last corner of a polygon is stored with its bits flipped
	FbxProperty corners = MakeArrayProperty( FbxProperty::Type::Int32Array );
	for( const Polygon& polygon : mesh.polygons )
	{
		for( u32 i = 0; i < polygon.cornerCount; ++i )
		{
			const i32 position = static_cast<i32>( mesh.corners[polygon.firstCorner + i].position );
			corners.int32s.push_back( i + 1 == polygon.cornerCount ? ~position : position );
		}
	}

	// Note: The polygons' layout is the same when its corners are, then the file's own edges stay
	const FbxNode* oldCorners      = object.FindChild( "PolygonVertexIndex" );
	const bool     bSameCorners    = oldCorners != nullptr && oldCorners->properties.size() == 1 && HaveSameValues( oldCorners->properties[0], corners );
	SetArrayChild( object, "Vertices", vertices );
	SetArrayChild( object, "PolygonVertexIndex", corners );
	if( !bSameCorners )
	{
		// Note: Each side once, as the corner it starts from, in the order they first appear
		FbxProperty             edges = MakeArrayProperty( FbxProperty::Type::Int32Array );
		std::unordered_set<u64> seen;
		u32                     cornerIndex = 0;
		for( const Polygon& polygon : mesh.polygons )
		{
			for( u32 i = 0; i < polygon.cornerCount; ++i, ++cornerIndex )
			{
				const u32 from = mesh.corners[polygon.firstCorner + i].position;
				const u32 to   = mesh.corners[polygon.firstCorner + ( i + 1 ) % polygon.cornerCount].position;
				if( seen.insert( ( static_cast<u64>( Min( from, to ) ) << 32 ) | Max( from, to ) ).second )
				{
					edges.int32s.push_back( static_cast<i32>( cornerIndex ) );
				}
			}
		}
		SetArrayChild( object, "Edges", edges );
	}

	// Note: Normals one per corner, UVs indexed per corner, as the FBX SDK writes them
	if( !mesh.normals.empty() )
	{
		FbxNode&    layer   = FindOrAddChild( object, "LayerElementNormal" );
		FbxProperty normals = MakeArrayProperty( FbxProperty::Type::DoubleArray );
		for( const Polygon& polygon : mesh.polygons )
		{
			for( u32 i = 0; i < polygon.cornerCount; ++i )
			{
				const u32  index  = mesh.corners[polygon.firstCorner + i].normal;
				const Vec3 normal = index != PolygonCorner::kNoIndex ? mesh.normals[index] : Vec3::V_Zero;
				normals.doubles.insert( normals.doubles.end(), { normal.x, normal.y, normal.z } );
			}
		}
		const u64 cornerCount = normals.doubles.size() / 3;
		SetStringChild( layer, "MappingInformationType", "ByPolygonVertex" );
		SetStringChild( layer, "ReferenceInformationType", "Direct" );
		SetArrayChild( layer, "Normals", normals );
		RemoveChild( layer, "NormalsIndex" );

		// Note: The handedness of the normals' tangent frame, which nothing here reads, kept when it still fits
		const FbxNode* weights = layer.FindChild( "NormalsW" );
		if( weights != nullptr && ( weights->properties.size() != 1 || weights->properties[0].GetArrayLength() != cornerCount ) )
		{
			RemoveChild( layer, "NormalsW" );
		}
	}

	if( !mesh.uvs.empty() )
	{
		FbxNode&    layer   = FindOrAddChild( object, "LayerElementUV" );
		FbxProperty uvs     = MakeArrayProperty( FbxProperty::Type::DoubleArray );
		FbxProperty indices = MakeArrayProperty( FbxProperty::Type::Int32Array );
		for( const Vec2& uv : mesh.uvs )
		{
			uvs.doubles.insert( uvs.doubles.end(), { uv.x, uv.y } );
		}
		for( const Polygon& polygon : mesh.polygons )
		{
			for( u32 i = 0; i < polygon.cornerCount; ++i )
			{
				const u32 index = mesh.corners[polygon.firstCorner + i].uv;
				indices.int32s.push_back( index != PolygonCorner::kNoIndex ? static_cast<i32>( index ) : 0 );
			}
		}
		SetStringChild( layer, "MappingInformationType", "ByPolygonVertex" );
		SetStringChild( layer, "ReferenceInformationType", "IndexToDirect" );
		SetArrayChild( layer, "UV", uvs );
		SetArrayChild( layer, "UVIndex", indices );
	}

	FbxNode&    layer     = FindOrAddChild( object, "LayerElementMaterial" );
	FbxProperty materials = MakeArrayProperty( FbxProperty::Type::Int32Array );
	materials.int32s      = materialIndices;
	SetStringChild( layer, "MappingInformationType", "ByPolygon" );
	SetStringChild( layer, "ReferenceInformationType", "IndexToDirect" );
	SetArrayChild( layer, "Materials", materials );
}

// Note: What a layer element needs besides its values: its index, version and name, and a line in the geometry's layer
// listing it. Elements WriteGeometry just made get them, ones the file had keep theirs
void CompleteLayers( FbxNode& object )
{
	// Note: A file's own geometry is left as it is unless an element was just added to it
	const bool bAdded = std::any_of( object.children.begin(), object.children.end(), []( const FbxNode& child ) {
		return child.name.starts_with( "LayerElement" ) && child.properties.empty();
	} );
	if( !bAdded )
		return;

	if( object.FindChild( "GeometryVersion" ) == nullptr )
	{
		FbxNode version;
		version.name       = "GeometryVersion";
		version.properties = { FbxProperty::MakeInt32( 124 ) };
		object.children.push_back( version );
	}

	FbxNode* layer = object.FindChild( "Layer" );
	if( layer == nullptr )
	{
		FbxNode newLayer;
		newLayer.name       = "Layer";
		newLayer.properties = { FbxProperty::MakeInt32( 0 ) };
		FbxNode version;
		version.name       = "Version";
		version.properties = { FbxProperty::MakeInt32( 100 ) };
		newLayer.children.push_back( version );
		object.children.push_back( newLayer );
		layer = &object.children.back();
	}

	for( const char* elementName : { "LayerElementNormal", "LayerElementMaterial", "LayerElementUV" } )
	{
		FbxNode* element = object.FindChild( elementName );
		if( element == nullptr )
			continue;

		if( element->properties.empty() )
		{
			element->properties = { FbxProperty::MakeInt32( 0 ) };
			FbxNode version;
			version.name       = "Version";
			version.properties = { FbxProperty::MakeInt32( std::string_view( elementName ) == "LayerElementNormal" ? 102 : 101 ) };
			FbxNode name;
			name.name       = "Name";
			name.properties = { FbxProperty::MakeString( std::string_view( elementName ) == "LayerElementUV" ? "UVChannel_1" : "" ) };
			element->children.insert( element->children.begin(), { version, name } );
		}

		const bool bListed = std::any_of( layer->children.begin(), layer->children.end(), [elementName]( const FbxNode& entry ) {
			return entry.name == "LayerElement" && GetString( entry, "Type" ) == elementName;
		} );
		if( bListed )
			continue;

		FbxNode entry;
		entry.name = "LayerElement";
		FbxNode type;
		type.name       = "Type";
		type.properties = { FbxProperty::MakeString( elementName ) };
		FbxNode typedIndex;
		typedIndex.name       = "TypedIndex";
		typedIndex.properties = { FbxProperty::MakeInt32( 0 ) };
		entry.children        = { type, typedIndex };
		layer->children.push_back( entry );
	}
}
FbxNode MakeConnection( std::string_view kind, i64 child, i64 parent )
{
	FbxNode connection;
	connection.name       = "C";
	connection.properties = { FbxProperty::MakeString( kind ), FbxProperty::MakeInt64( child ), FbxProperty::MakeInt64( parent ) };
	return connection;
}

// Note: Sets a value of an object's Properties70, adding the P node when it isn't there, leaving it when it already
// has those values
void SetPropertyValues( FbxNode& object, std::string_view name, std::string_view type, const std::vector<double>& values )
{
	FbxNode& list = FindOrAddChild( object, "Properties70" );
	for( FbxNode& entry : list.children )
	{
		if( entry.properties.empty() || entry.properties[0].bytes != name )
			continue;

		bool bSame = entry.properties.size() == 4 + values.size();
		for( u64 i = 0; bSame && i < values.size(); ++i )
		{
			bSame = GetNumber( entry.properties[4 + i] ) == values[i];
		}
		if( bSame )
			return;

		entry.properties.resize( 4 );
		for( const double value : values )
		{
			entry.properties.push_back( FbxProperty::MakeDouble( value ) );
		}
		return;
	}

	FbxNode entry;
	entry.name       = "P";
	entry.properties = { FbxProperty::MakeString( name ), FbxProperty::MakeString( type ), FbxProperty::MakeString( "" ), FbxProperty::MakeString( "A" ) };
	for( const double value : values )
	{
		entry.properties.push_back( FbxProperty::MakeDouble( value ) );
	}
	list.children.push_back( entry );
}

// Note: The material values a texture can be connected to, the first is the one written, the others read as the same
struct TextureSlot
{
	std::string MaterialData::* texture;
	std::vector<std::string>    properties;
};

const std::vector<TextureSlot>& GetTextureSlots()
{
	static const std::vector<TextureSlot> kSlots = { { &MaterialData::diffuseTexture, { "DiffuseColor" } },
		                                             { &MaterialData::opacityTexture, { "TransparentColor", "TransparencyFactor" } },
		                                             { &MaterialData::emissiveTexture, { "EmissiveColor" } },
		                                             { &MaterialData::normalTexture, { "NormalMap", "Bump" } } };
	return kSlots;
}

// Note: The file part of a texture's name, as the project may name it with its folders
std::string GetFileName( const std::string& textureName )
{
	const u64 slash = textureName.find_last_of( "/\\" );
	return slash == std::string::npos ? textureName : textureName.substr( slash + 1 );
}

// Note: Writes the model's materials into the file's materials of the same name, only those whose values changed.
// Colours and shininess go to the Phong values, textures are connected to the value they stand for, reusing a texture
// object of the file with the same file name or adding one with its video
void WriteMaterials( const ModelAsset& asset, FbxNode& objects, FbxNode& links, i64& nextId, std::vector<FbxNode>& newObjects, std::vector<FbxNode>& newLinks )
{
	std::unordered_map<i64, const FbxNode*> objectById;
	for( const FbxNode& object : objects.children )
	{
		objectById[GetObjectId( object )] = &object;
	}

	const FbxDocument&            source           = *asset.sourceDocument;
	const std::vector<Connection> connections      = ReadConnections( source );
	const FbxNode*                materialTemplate = FindTemplate( source, "Material" );
	for( const MaterialData& material : asset.materials )
	{
		FbxNode* object = nullptr;
		for( FbxNode& candidate : objects.children )
		{
			if( candidate.name == "Material" && GetObjectName( candidate ) == material.name )
			{
				object = &candidate;
				break;
			}
		}
		if( object == nullptr )
			continue;

		const i64          id       = GetObjectId( *object );
		const MaterialData original = ReadMaterial( *object, materialTemplate, connections, objectById );

		if( !( original.diffuseColor == material.diffuseColor ) )
		{
			SetPropertyValues( *object, "DiffuseColor", "Color", { material.diffuseColor.r, material.diffuseColor.g, material.diffuseColor.b } );
			SetPropertyValues( *object, "DiffuseFactor", "Number", { 1.0 } );
		}

		// Note: A connected texture replaces the emissive colour, so with one the factor carries its strength
		const Color emissive = material.GetEmissiveColor();
		if( !( original.GetEmissiveColor() == emissive ) || original.emissiveTexture != material.emissiveTexture )
		{
			if( material.emissiveTexture.empty() )
			{
				SetPropertyValues( *object, "EmissiveColor", "Color", { emissive.r, emissive.g, emissive.b } );
				SetPropertyValues( *object, "EmissiveFactor", "Number", { 1.0 } );
			}
			else
			{
				SetPropertyValues( *object, "EmissiveFactor", "Number", { ( emissive.r + emissive.g + emissive.b ) / 3.0 } );
			}
		}

		if( original.shininess != material.shininess )
		{
			SetPropertyValues( *object, "ShininessExponent", "Number", { material.shininess } );
		}

		for( const TextureSlot& slot : GetTextureSlots() )
		{
			const std::string& wanted = material.*slot.texture;
			if( original.*slot.texture == wanted )
				continue;

			// Note: The old texture lets go of the material, the texture itself stays in the file
			std::erase_if( links.children, [&]( const FbxNode& link ) {
				return link.properties.size() >= 4 && link.properties[0].bytes == "OP" && link.properties[2].integer == id &&
				       std::find( slot.properties.begin(), slot.properties.end(), link.properties[3].bytes ) != slot.properties.end();
			} );
			if( wanted.empty() )
				continue;

			const std::string fileName  = GetFileName( wanted );
			i64               textureId = 0;
			for( const FbxNode& candidate : objects.children )
			{
				if( candidate.name == "Texture" && GetTextureFileName( candidate ) == fileName )
				{
					textureId = GetObjectId( candidate );
					break;
				}
			}
			for( const FbxNode& candidate : newObjects )
			{
				if( textureId == 0 && candidate.name == "Texture" && GetTextureFileName( candidate ) == fileName )
				{
					textureId = GetObjectId( candidate );
				}
			}

			if( textureId == 0 )
			{
				textureId           = nextId++;
				const i64 videoId   = nextId++;
				FbxNode   texture;
				texture.name       = "Texture";
				texture.properties = { FbxProperty::MakeInt64( textureId ), FbxProperty::MakeString( fileName + kNameSeparator + "Texture" ), FbxProperty::MakeString( "" ) };
				auto addString = []( FbxNode& node, const char* childName, const std::string& value ) {
					FbxNode child;
					child.name       = childName;
					child.properties = { FbxProperty::MakeString( value ) };
					node.children.push_back( child );
				};
				addString( texture, "Type", "TextureVideoClip" );
				addString( texture, "TextureName", fileName + kNameSeparator + "Texture" );
				addString( texture, "Media", fileName + kNameSeparator + "Video" );
				addString( texture, "FileName", fileName );
				addString( texture, "RelativeFilename", fileName );

				FbxNode video;
				video.name       = "Video";
				video.properties = { FbxProperty::MakeInt64( videoId ), FbxProperty::MakeString( fileName + kNameSeparator + "Video" ), FbxProperty::MakeString( "Clip" ) };
				addString( video, "Type", "Clip" );
				addString( video, "Filename", fileName );
				addString( video, "RelativeFilename", fileName );

				newObjects.push_back( texture );
				newObjects.push_back( video );
				newLinks.push_back( MakeConnection( "OO", videoId, textureId ) );
			}

			FbxNode link = MakeConnection( "OP", textureId, id );
			link.properties.push_back( FbxProperty::MakeString( slot.properties[0] ) );
			newLinks.push_back( link );
		}
	}
}
// Note: Definitions counts every kind of object the file has, and all of them together
void UpdateDefinitionCounts( FbxDocument& document )
{
	FbxNode*       definitions = document.FindNode( "Definitions" );
	const FbxNode* objects     = document.FindNode( "Objects" );
	if( definitions == nullptr || objects == nullptr )
		return;

	i64 total = 0;
	for( FbxNode& type : definitions->children )
	{
		if( type.name != "ObjectType" || type.properties.empty() )
			continue;

		FbxNode* count = type.FindChild( "Count" );
		if( count == nullptr || count->properties.empty() )
			continue;

		if( type.properties[0].bytes != "GlobalSettings" )
		{
			count->properties[0].integer = std::count_if( objects->children.begin(), objects->children.end(), [&type]( const FbxNode& object ) { return object.name == type.properties[0].bytes; } );
		}
		total += count->properties[0].integer;
	}

	if( FbxNode* count = definitions->FindChild( "Count" ); count != nullptr && !count->properties.empty() )
	{
		count->properties[0].integer = total;
	}
}
} // namespace

bool FbxFile::Export( std::string_view path, const ModelAsset& asset )
{
	if( asset.sourceDocument == nullptr )
	{
		GAIA_ERROR( "FbxFile: only models read from an FBX file can be saved as FBX for now, {} isn't written", path );
		return false;
	}

	FbxDocument document = *asset.sourceDocument;
	FbxNode*    objects  = document.FindNode( "Objects" );
	FbxNode*    links    = document.FindNode( "Connections" );
	if( objects == nullptr || links == nullptr )
	{
		GAIA_ERROR( "FbxFile: the model's FBX file has no objects or connections, {} isn't written", path );
		return false;
	}

	// Note: Models the asset no longer has are gone with their geometry. Their children move up to their parent
	std::unordered_set<i64> kept;
	for( const ModelNode& node : asset.nodes )
	{
		kept.insert( node.sourceId );
		kept.insert( node.sourceGeometryId );
	}

	std::unordered_set<i64> removed;
	for( const FbxNode& object : objects->children )
	{
		const i64 id = GetObjectId( object );
		if( ( object.name == "Model" || ( object.name == "Geometry" && object.properties.size() > 2 && object.properties[2].bytes == "Mesh" ) ) && !kept.contains( id ) )
		{
			removed.insert( id );
		}
	}

	std::unordered_map<i64, i64> parentOf;
	for( const FbxNode& link : links->children )
	{
		if( link.properties.size() >= 3 && link.properties[0].bytes == "OO" && removed.contains( link.properties[1].integer ) )
		{
			parentOf[link.properties[1].integer] = link.properties[2].integer;
		}
	}
	for( FbxNode& link : links->children )
	{
		if( link.properties.size() >= 3 && link.properties[0].bytes == "OO" && !removed.contains( link.properties[1].integer ) )
		{
			i64& parent = link.properties[2].integer;
			while( removed.contains( parent ) && parentOf.contains( parent ) )
			{
				parent = parentOf[parent];
			}
		}
	}
	std::erase_if( links->children, [&removed]( const FbxNode& link ) {
		return link.properties.size() >= 3 && ( removed.contains( link.properties[1].integer ) || removed.contains( link.properties[2].integer ) );
	} );
	std::erase_if( objects->children, [&removed]( const FbxNode& object ) { return removed.contains( GetObjectId( object ) ); } );

	// Note: Ids for new objects, after every id the file uses
	i64 nextId = 1;
	for( const FbxNode& object : objects->children )
	{
		nextId = std::max( nextId, GetObjectId( object ) + 1 );
	}

	std::unordered_map<i64, FbxNode*> objectById;
	std::unordered_map<std::string, i64> materialByName;
	for( FbxNode& object : objects->children )
	{
		objectById[GetObjectId( object )] = &object;
		if( object.name == "Material" )
		{
			materialByName.try_emplace( GetObjectName( object ), GetObjectId( object ) );
		}
	}

	// Note: New nodes get new models first, so every node has an id its children can point at
	std::vector<i64>     nodeIds( asset.nodes.size() );
	std::vector<FbxNode> newObjects;
	std::vector<FbxNode> newLinks;
	for( u64 i = 0; i < asset.nodes.size(); ++i )
	{
		const ModelNode& node = asset.nodes[i];
		nodeIds[i]            = node.sourceId != 0 && objectById.contains( node.sourceId ) ? node.sourceId : nextId++;
	}

	for( u64 i = 0; i < asset.nodes.size(); ++i )
	{
		const ModelNode& node    = asset.nodes[i];
		const i64        modelId = nodeIds[i];
		const bool       bNew    = node.sourceId == 0 || !objectById.contains( node.sourceId );
		const std::string objectName = node.name + kNameSeparator + "Model";

		if( bNew )
		{
			// Note: A new model holds its whole local transform as translation, rotation and scaling
			FbxNode model;
			model.name       = "Model";
			model.properties = { FbxProperty::MakeInt64( modelId ), FbxProperty::MakeString( objectName ), FbxProperty::MakeString( node.geometry < asset.geometries.size() ? "Mesh" : "Null" ) };
			FbxNode version;
			version.name       = "Version";
			version.properties = { FbxProperty::MakeInt32( 232 ) };
			FbxNode properties;
			properties.name     = "Properties70";
			properties.children = { MakeVectorProperty( "Lcl Translation", node.transform.position ), MakeVectorProperty( "Lcl Rotation", GetEulerDegrees( node.transform.rotation ) ),
				                    MakeVectorProperty( "Lcl Scaling", node.transform.scale ) };
			model.children = { version, properties };
			newObjects.push_back( model );

			const i64 parentId = node.parent < asset.nodes.size() ? nodeIds[node.parent] : 0;
			newLinks.push_back( MakeConnection( "OO", modelId, parentId ) );
		}
		else if( objectById[modelId]->properties.size() > 1 && objectById[modelId]->properties[1].bytes != objectName )
		{
			objectById[modelId]->properties[1].bytes = objectName;
		}

		if( node.geometry >= asset.geometries.size() )
			continue;

		// Note: The model's materials in connection order, the polygons' material indices count them. A material
		// the model didn't use yet is connected to it, one the file doesn't have can't be
		std::vector<i64> modelMaterials;
		for( const FbxNode& link : links->children )
		{
			if( link.properties.size() >= 3 && link.properties[0].bytes == "OO" && link.properties[2].integer == modelId && objectById.contains( link.properties[1].integer ) &&
			    objectById[link.properties[1].integer]->name == "Material" )
			{
				modelMaterials.push_back( link.properties[1].integer );
			}
		}

		const PolygonMesh& mesh = asset.geometries[node.geometry];
		std::vector<i32>   materialIndices;
		for( const Polygon& polygon : mesh.polygons )
		{
			i32        index      = 0;
			const auto materialIt = materialByName.find( polygon.materialSlot );
			if( materialIt != materialByName.end() )
			{
				const auto used = std::find( modelMaterials.begin(), modelMaterials.end(), materialIt->second );
				if( used == modelMaterials.end() )
				{
					modelMaterials.push_back( materialIt->second );
					newLinks.push_back( MakeConnection( "OO", materialIt->second, modelId ) );
				}
				index = static_cast<i32>( std::find( modelMaterials.begin(), modelMaterials.end(), materialIt->second ) - modelMaterials.begin() );
			}
			else if( !polygon.materialSlot.empty() )
			{
				GAIA_WARN( "FbxFile: material {} of {} isn't in the file, its polygons use the model's first material", polygon.materialSlot, node.name );
			}
			materialIndices.push_back( index );
		}

		const bool bNewGeometry = node.sourceGeometryId == 0 || !objectById.contains( node.sourceGeometryId );
		if( bNewGeometry )
		{
			FbxNode geometry;
			geometry.name       = "Geometry";
			geometry.properties = { FbxProperty::MakeInt64( nextId ), FbxProperty::MakeString( kNameSeparator + "Geometry" ), FbxProperty::MakeString( "Mesh" ) };
			WriteGeometry( geometry, mesh, materialIndices );
			CompleteLayers( geometry );
			newObjects.push_back( geometry );
			newLinks.push_back( MakeConnection( "OO", nextId, modelId ) );
			++nextId;
		}
		else
		{
			FbxNode&  geometry      = *objectById[node.sourceGeometryId];
			const u64 positionCount = GetDoubles( &geometry, "Vertices" ) != nullptr ? GetDoubles( &geometry, "Vertices" )->size() / 3 : 0;
			WriteGeometry( geometry, mesh, materialIndices );
			CompleteLayers( geometry );

			// Note: Skin weights point at the control points by index, until skins are read they can't follow
			const bool bSkinned = std::any_of( links->children.begin(), links->children.end(), [&]( const FbxNode& link ) {
				return link.properties.size() >= 3 && link.properties[2].integer == node.sourceGeometryId && objectById.contains( link.properties[1].integer ) &&
				       objectById[link.properties[1].integer]->name == "Deformer";
			} );
			if( bSkinned && positionCount != mesh.positions.size() )
			{
				GAIA_WARN( "FbxFile: {} is skinned and its vertex count changed, its skin weights weren't updated and may not fit", node.name );
			}
		}
	}

	WriteMaterials( asset, *objects, *links, nextId, newObjects, newLinks );
	objects->children.insert( objects->children.end(), newObjects.begin(), newObjects.end() );
	links->children.insert( links->children.end(), newLinks.begin(), newLinks.end() );
	UpdateDefinitionCounts( document );
	return document.Write( path );
}