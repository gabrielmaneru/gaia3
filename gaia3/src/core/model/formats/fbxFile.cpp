#include "fbxFile.h"

#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/formats/fbxDocument.h>
#include <core/model/formats/fbxTransformParts.h>
#include <core/system/log.h>
#include <core/utils/containers.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <unordered_map>
#include <unordered_set>

namespace
{
// Note: Names are the name, a separator of 0 and 1, and then the class, like "Body\x00\x01Model"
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

// Note: Each program writes numbers as doubles, floats or integers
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

// Note: Properties of our own in the AnimationStack of a clip, as an FBX only has marks for the whole file. Each mark has one for its name and
// another for its time, counted from 0
constexpr const char* kGroundSpeedName = "GroundSpeed";

std::string GetMarkName( size_t index )
{
	return "Mark" + std::to_string( index );
}

std::string GetMarkTimeName( size_t index )
{
	return GetMarkName( index ) + "Time";
}

// Reads the values in an object's Properties70, or the defaults of its template in Definitions
class PropertyReader
{
public:
	PropertyReader( const FbxNode& object, const FbxNode* objectTemplate )
	    : m_Object( object.FindChild( "Properties70" ) ), m_Template( objectTemplate )
	{
	}

	// Note: The value of a property starts at its fifth field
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

	// Note: Not a double, as large times in ticks would lose precision
	i64 GetInteger( std::string_view name, i64 fallback ) const
	{
		const FbxNode* entry = Find( name );
		if( entry == nullptr || entry->properties.size() < 5 )
			return fallback;

		const FbxProperty& value = entry->properties[4];
		return value.type == FbxProperty::Type::Double || value.type == FbxProperty::Type::Float ? static_cast<i64>( value.number ) : value.integer;
	}

	double GetNumber( std::string_view name, double fallback ) const
	{
		const FbxNode* entry = Find( name );
		return entry != nullptr && entry->properties.size() > 4 ? ::GetNumber( entry->properties[4] ) : fallback;
	}

	std::string GetText( std::string_view name ) const
	{
		const FbxNode* entry = Find( name );
		return entry != nullptr && entry->properties.size() > 4 ? entry->properties[4].bytes : std::string();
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

TransformParts ReadTransformParts( const PropertyReader& properties )
{
	TransformParts parts;
	parts.translation    = properties.GetVec3( "Lcl Translation", Vec3::V_Zero );
	parts.rotation       = properties.GetVec3( "Lcl Rotation", Vec3::V_Zero );
	parts.scaling        = properties.GetVec3( "Lcl Scaling", Vec3::V_One );
	parts.rotationOrder  = static_cast<EulerOrder>( Clamp( static_cast<int>( properties.GetNumber( "RotationOrder", 0.0 ) ), 0, 5 ) );
	parts.preRotation    = properties.GetVec3( "PreRotation", Vec3::V_Zero );
	parts.postRotation   = properties.GetVec3( "PostRotation", Vec3::V_Zero );
	parts.rotationOffset = properties.GetVec3( "RotationOffset", Vec3::V_Zero );
	parts.rotationPivot  = properties.GetVec3( "RotationPivot", Vec3::V_Zero );
	parts.scalingOffset  = properties.GetVec3( "ScalingOffset", Vec3::V_Zero );
	parts.scalingPivot   = properties.GetVec3( "ScalingPivot", Vec3::V_Zero );
	return parts;
}

Matrix44 GetGeometricMatrix( const PropertyReader& properties )
{
	return MakeTranslation( properties.GetVec3( "GeometricTranslation", Vec3::V_Zero ) ) * GetMatrix44FromEuler( properties.GetVec3( "GeometricRotation", Vec3::V_Zero ), EulerOrder::XYZ ) * MakeScale( properties.GetVec3( "GeometricScaling", Vec3::V_One ) );
}

// Note: The frame rate of each TimeMode of FBX, where 14 is a custom one
constexpr double kTimeModeRates[] = { 30.0, 120.0, 100.0, 60.0, 50.0, 48.0, 30.0, 29.97, 29.97, 30.0, 25.0, 24.0, 1000.0, 23.976, 0.0, 96.0, 72.0, 59.94 };

// Note: 30 when the file doesn't say
double GetFrameRate( const FbxDocument& document )
{
	const FbxNode* settings = document.FindNode( "GlobalSettings" );
	if( settings == nullptr )
		return 30.0;

	const PropertyReader properties( *settings, nullptr );
	const int            mode = static_cast<int>( properties.GetNumber( "TimeMode", 0.0 ) );
	const double         rate = mode >= 0 && mode < static_cast<int>( std::size( kTimeModeRates ) ) ? kTimeModeRates[mode] : 30.0;
	if( rate > 0.0 )
		return rate;

	const double custom = properties.GetNumber( "CustomFrameRate", 30.0 );
	return custom > 0.0 ? custom : 30.0;
}

// Note: The unit of an FBX file is UnitScaleFactor centimeters
Matrix44 GetFileToModel( const FbxDocument& document )
{
	const FbxNode* settings = document.FindNode( "GlobalSettings" );
	if( settings == nullptr )
		return Matrix44();

	const PropertyReader properties( *settings, nullptr );
	const int            upAxis    = static_cast<int>( properties.GetNumber( "UpAxis", 1.0 ) );
	const int            frontAxis = static_cast<int>( properties.GetNumber( "FrontAxis", 2.0 ) );
	const int            coordAxis = static_cast<int>( properties.GetNumber( "CoordAxis", 0.0 ) );
	const float          upSign    = static_cast<float>( properties.GetNumber( "UpAxisSign", 1.0 ) );
	const float          frontSign = static_cast<float>( properties.GetNumber( "FrontAxisSign", 1.0 ) );
	const float          coordSign = static_cast<float>( properties.GetNumber( "CoordAxisSign", 1.0 ) );
	const float          meters    = static_cast<float>( properties.GetNumber( "UnitScaleFactor", 1.0 ) ) * 0.01f;

	Matrix44 matrix = MakeScale( Vec3( meters, meters, meters ) );
	if( upAxis >= 0 && upAxis <= 2 && frontAxis >= 0 && frontAxis <= 2 && coordAxis >= 0 && coordAxis <= 2 )
	{
		// Note: Each row takes an axis of the file: X its coordinate axis, Y its up axis and Z its front axis
		matrix.col[0] = Vec4::V_Zero;
		matrix.col[1] = Vec4::V_Zero;
		matrix.col[2] = Vec4::V_Zero;
		matrix.Set( coordAxis, 0, coordSign * meters );
		matrix.Set( upAxis, 1, upSign * meters );
		matrix.Set( frontAxis, 2, frontSign * meters );
	}

	// Note: The matrix needs an inverse, to place things in the file
	if( !matrix.IsInvertible() )
	{
		GAIA_WARN( "FbxFile: a unit scale of {} or two settings on one axis squash the model flat, using centimeters and the file's own axes", meters * 100.0f );
		return MakeScale( Vec3( 0.01f, 0.01f, 0.01f ) );
	}
	return matrix;
}

struct LayerMapping
{
	const FbxNode* element = nullptr;
	std::string    mapping;
	bool           bIndexed = false;
	const FbxNode* indices  = nullptr;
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

// Note: kNoIndex when the layer has nothing for that vertex
u32 GetLayerIndex( const LayerMapping& layer, u32 vertexIndex, u32 positionIndex, u32 polygonIndex )
{
	u32 key = vertexIndex;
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
		return PolygonVertex::kNoIndex;

	const i32 index = layer.indices->properties[0].int32s[key];
	return index >= 0 ? static_cast<u32>( index ) : PolygonVertex::kNoIndex;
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

// Note: The last index of each polygon is negative, with its bits flipped
bool ReadGeometry( const FbxNode& object, const std::vector<std::string>& slots, PolygonMesh& outMesh, std::string& outError )
{
	const std::vector<double>* positionValues = GetDoubles( &object, "Vertices" );
	const std::vector<i32>*    indices        = GetInt32s( &object, "PolygonVertexIndex" );
	if( positionValues == nullptr || indices == nullptr )
	{
		outError = "it has no vertices or polygons";
		return false;
	}

	for( u64 i = 0; i + 2 < positionValues->size(); i += 3 )
	{
		outMesh.positions.push_back( Vec3( static_cast<float>( ( *positionValues )[i] ), static_cast<float>( ( *positionValues )[i + 1] ), static_cast<float>( ( *positionValues )[i + 2] ) ) );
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
	for( u32 vertexIndex = 0; vertexIndex < indices->size(); ++vertexIndex )
	{
		const i32 raw      = ( *indices )[vertexIndex];
		const u32 position = static_cast<u32>( raw < 0 ? ~raw : raw );
		if( position >= outMesh.positions.size() )
		{
			outError = "a polygon uses a vertex it doesn't have";
			return false;
		}

		const u32     polygonIndex = static_cast<u32>( outMesh.polygons.size() );
		PolygonVertex vertex;
		vertex.position = position;
		vertex.normal   = normals != nullptr ? GetLayerIndex( normalLayer, vertexIndex, position, polygonIndex ) : PolygonVertex::kNoIndex;
		vertex.uv       = uvs != nullptr ? GetLayerIndex( uvLayer, vertexIndex, position, polygonIndex ) : PolygonVertex::kNoIndex;
		vertex.normal   = vertex.normal < outMesh.normals.size() ? vertex.normal : PolygonVertex::kNoIndex;
		vertex.uv       = vertex.uv < outMesh.uvs.size() ? vertex.uv : PolygonVertex::kNoIndex;
		outMesh.vertices.push_back( vertex );
		++polygon.vertexCount;

		if( raw < 0 )
		{
			// Note: There is one material per polygon, or one for all of them
			const u32 key = materialLayer.mapping == "AllSame" ? 0 : polygonIndex;
			if( materials != nullptr && key < materials->size() && ( *materials )[key] >= 0 && static_cast<u64>( ( *materials )[key] ) < slots.size() )
			{
				polygon.materialSlot = slots[( *materials )[key]];
			}
			else if( !slots.empty() )
			{
				polygon.materialSlot = slots[0];
			}

			if( polygon.vertexCount >= 3 )
			{
				outMesh.polygons.push_back( polygon );
			}
			polygon             = Polygon();
			polygon.firstVertex = static_cast<u32>( outMesh.vertices.size() );
		}
	}
	return true;
}

// Note: Only the file name matters, as textures are found by name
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

// A Model node, and the bone made from it with the same index
struct FbxModel
{
	TransformParts parts;

	// Note: Only moves the geometry, and not the children
	Matrix44 geometricMatrix;

	// Note: The geometry has indices into this list
	std::vector<std::string> materialSlots;
	const FbxNode*           geometry = nullptr;
};

// The objects of a document and their connections
struct ImportedScene
{
	// Note: Null when the object doesn't exist or has another type
	const FbxNode* FindObject( i64 id, std::string_view type ) const
	{
		const auto object = objects.find( id );
		return object != objects.end() && object->second->name == type ? object->second : nullptr;
	}

	std::vector<const FbxNode*> FindChildren( const FbxNode& parent, std::string_view type ) const
	{
		std::vector<const FbxNode*> children;
		for( const Connection& connection : connections )
		{
			const FbxNode* child = connection.parent == GetObjectId( parent ) && connection.kind == "OO" ? FindObject( connection.child, type ) : nullptr;
			if( child != nullptr )
			{
				children.push_back( child );
			}
		}
		return children;
	}

	// Note: kNoIndex when the object isn't a model
	u32 FindBone( i64 modelId ) const
	{
		const auto bone = boneOfModel.find( modelId );
		return bone != boneOfModel.end() ? bone->second : ModelSource::kNoIndex;
	}

	const FbxDocument*                      document   = nullptr;
	const FbxNode*                          objectList = nullptr;
	std::unordered_map<i64, const FbxNode*> objects;
	std::vector<Connection>                 connections;

	// Note: Filled while the objects are read
	std::vector<FbxModel>        models;
	std::unordered_map<i64, u32> boneOfModel;
	std::unordered_map<i64, u32> meshOfGeometry;
};

MaterialData ReadMaterial( const ImportedScene& scene, const FbxNode& object, const FbxNode* objectTemplate )
{
	const PropertyReader properties( object, objectTemplate );
	const i64            id = GetObjectId( object );

	MaterialData material;
	material.name      = GetObjectName( object );
	material.shininess = static_cast<float>( properties.GetNumber( "ShininessExponent", 0.0 ) );

	// Note: A texture connected to a color replaces it
	for( const Connection& connection : scene.connections )
	{
		const FbxNode* texture = connection.parent == id && connection.kind == "OP" ? scene.FindObject( connection.child, "Texture" ) : nullptr;
		if( texture == nullptr )
			continue;

		const std::string fileName = GetTextureFileName( *texture );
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
	// Note: A black color stays unset, so that an emissive texture connected later isn't darkened
	const Color emissiveColor( emissive.x * emissiveFactor, emissive.y * emissiveFactor, emissive.z * emissiveFactor );
	if( !material.emissiveTexture.empty() || !( emissiveColor == Color::V_Black ) )
	{
		material.emissiveColor = emissiveColor;
	}
	return material;
}

// Note: 16 doubles, column by column. Identity when the node doesn't have it
Matrix44 ReadMatrix( const FbxNode* node, std::string_view childName )
{
	const std::vector<double>* values = GetDoubles( node, childName );
	Matrix44                   matrix;
	if( values == nullptr || values->size() != 16 )
		return matrix;

	for( int column = 0; column < 4; ++column )
	{
		matrix.col[column] = Vec4( static_cast<float>( ( *values )[column * 4] ), static_cast<float>( ( *values )[column * 4 + 1] ), static_cast<float>( ( *values )[column * 4 + 2] ), static_cast<float>( ( *values )[column * 4 + 3] ) );
	}
	return matrix;
}

// Note: A cluster is one bone. Its positions and weights go into the weights of the geometry
void ReadCluster( const ImportedScene& scene, const FbxNode& cluster, ModelSource::Skin& skin, PolygonMesh& mesh )
{
	ModelSource::SkinBone bone;
	for( const FbxNode* model : scene.FindChildren( cluster, "Model" ) )
	{
		bone.bone = scene.FindBone( GetObjectId( *model ) );
	}
	bone.meshBindMatrix = ReadMatrix( &cluster, "Transform" );
	bone.boneBindMatrix = ReadMatrix( &cluster, "TransformLink" );

	const u32 boneIndex = static_cast<u32>( skin.bones.size() );
	skin.bones.push_back( bone );

	const std::vector<i32>*    indices = GetInt32s( &cluster, "Indexes" );
	const std::vector<double>* weights = GetDoubles( &cluster, "Weights" );
	if( indices == nullptr || weights == nullptr )
		return;

	for( u64 i = 0; i < indices->size() && i < weights->size(); ++i )
	{
		const i32 position = ( *indices )[i];
		if( position >= 0 && static_cast<u64>( position ) < mesh.weights.size() )
		{
			mesh.weights[position].push_back( VertexWeight{ boneIndex, static_cast<float>( ( *weights )[i] ) } );
		}
	}
}

u32 FindSkinMesh( const ImportedScene& scene, const FbxNode& skin )
{
	u32 mesh = ModelSource::kNoIndex;
	for( const Connection& connection : scene.connections )
	{
		const auto found = scene.meshOfGeometry.find( connection.parent );
		if( connection.child == GetObjectId( skin ) && connection.kind == "OO" && found != scene.meshOfGeometry.end() )
		{
			mesh = found->second;
		}
	}
	return mesh;
}

void ReadSkins( const ImportedScene& scene, ModelSource& source )
{
	for( const FbxNode& object : scene.objectList->children )
	{
		if( object.name != "Deformer" || object.properties.size() < 3 || object.properties[2].bytes != "Skin" )
			continue;

		const u32 meshIndex = FindSkinMesh( scene, object );
		if( meshIndex >= source.meshes.size() )
			continue;

		ModelSource::Skin skin;
		PolygonMesh&      mesh = source.meshes[meshIndex].geometry;
		mesh.weights.assign( mesh.positions.size(), {} );
		for( const FbxNode* cluster : scene.FindChildren( object, "Deformer" ) )
		{
			ReadCluster( scene, *cluster, skin, mesh );
		}
		source.meshes[meshIndex].skin = std::move( skin );
	}
}

// Note: Only reads the first bind pose of the file
void ReadBindPose( const ImportedScene& scene, ModelSource& source )
{
	for( const FbxNode& object : scene.objectList->children )
	{
		if( object.name != "Pose" || object.properties.size() < 3 || object.properties[2].bytes != "BindPose" )
			continue;

		for( const FbxNode& entry : object.children )
		{
			const FbxNode* nodeId = entry.FindChild( "Node" );
			if( entry.name != "PoseNode" || nodeId == nullptr || nodeId->properties.empty() )
				continue;

			const u32 bone = scene.FindBone( nodeId->properties[0].integer );
			if( bone != ModelSource::kNoIndex )
			{
				source.bones[bone].bBound     = true;
				source.bones[bone].bindMatrix = ReadMatrix( &entry, "Matrix" );
			}
		}
		return;
	}
}

// Note: Keys that share their attributes store them once. AnimationClip uses the same flags as FBX, so they are kept as they are
AnimationClip::Curve ReadCurve( const FbxNode& object )
{
	AnimationClip::Curve curve;
	if( const FbxNode* defaultValue = object.FindChild( "Default" ); defaultValue != nullptr && !defaultValue->properties.empty() )
	{
		curve.defaultValue = static_cast<float>( GetNumber( defaultValue->properties[0] ) );
	}

	const FbxNode* times     = object.FindChild( "KeyTime" );
	const FbxNode* values    = object.FindChild( "KeyValueFloat" );
	const FbxNode* flags     = object.FindChild( "KeyAttrFlags" );
	const FbxNode* data      = object.FindChild( "KeyAttrDataFloat" );
	const FbxNode* refCounts = object.FindChild( "KeyAttrRefCount" );
	if( times == nullptr || values == nullptr || times->properties.empty() || values->properties.empty() )
		return curve;

	const std::vector<i64>&   keyTimes  = times->properties[0].int64s;
	const std::vector<float>& keyValues = values->properties[0].floats;
	for( u64 i = 0; i < keyTimes.size() && i < keyValues.size(); ++i )
	{
		curve.keys.push_back( AnimationClip::Key{ keyTimes[i], keyValues[i] } );
	}

	if( flags == nullptr || data == nullptr || refCounts == nullptr || flags->properties.empty() || data->properties.empty() || refCounts->properties.empty() )
		return curve;

	u64 key = 0;
	for( u64 run = 0; run < refCounts->properties[0].int32s.size() && run < flags->properties[0].int32s.size(); ++run )
	{
		for( i32 count = 0; count < refCounts->properties[0].int32s[run] && key < curve.keys.size(); ++count, ++key )
		{
			curve.keys[key].flags = flags->properties[0].int32s[run];
			for( u64 i = 0; i < 4 && run * 4 + i < data->properties[0].floats.size(); ++i )
			{
				curve.keys[key].data[i] = data->properties[0].floats[run * 4 + i];
			}
		}
	}
	return curve;
}

// Note: An AnimationCurveNode for the "Lcl Translation", "Lcl Rotation" or "Lcl Scaling" of a model
struct FbxChannel
{
	std::string            property;
	AnimationClip::Channel curves;
};

struct FbxLayer
{
	std::string             name;
	std::vector<FbxChannel> channels;
};

bool GetTarget( std::string_view property, AnimationClip::Target& outTarget )
{
	if( property == "Lcl Translation" )
	{
		outTarget = AnimationClip::Target::Position;
		return true;
	}
	if( property == "Lcl Rotation" )
	{
		outTarget = AnimationClip::Target::Rotation;
		return true;
	}
	if( property == "Lcl Scaling" )
	{
		outTarget = AnimationClip::Target::Scale;
		return true;
	}
	return false;
}

// Note: Samples the transform once a frame from start to stop, and makes linear keys for position, rotation and scale
void BakeBone( u32 bone, const TransformParts& parts, const std::vector<const FbxChannel*>& channels, i64 start, i64 stop, double frameRate, AnimationClip::Layer& outLayer )
{
	AnimationClip::Channel      baked[3];
	const AnimationClip::Target targets[3] = { AnimationClip::Target::Position, AnimationClip::Target::Rotation, AnimationClip::Target::Scale };
	for( int i = 0; i < 3; ++i )
	{
		baked[i].bone   = bone;
		baked[i].target = targets[i];
		for( std::optional<AnimationClip::Curve>& curve : baked[i].curves )
		{
			curve = AnimationClip::Curve();
		}
	}

	const i64 ticksPerFrame = Max<i64>( 1, static_cast<i64>( std::llround( static_cast<double>( AnimationClip::kTicksPerSecond ) / Max( frameRate, 1.0 ) ) ) );
	Vec3      previousDegrees;
	bool      bFirst = true;
	for( i64 time = start;; time = Min( time + ticksPerFrame, stop ) )
	{
		TransformParts posed = parts;
		for( const FbxChannel* channel : channels )
		{
			posed.SetPart( channel->property, channel->curves.Sample( time ) );
		}

		const ScaledTransform transform = GetScaledTransformFromMatrix44( posed.ToMatrix44() );
		Vec3                  degrees   = GetEulerFromQuat( transform.rotation, EulerOrder::XYZ );
		degrees                         = bFirst ? degrees : GetNearestTurn( degrees, previousDegrees );
		previousDegrees                 = degrees;
		bFirst                          = false;

		const Vec3 values[3] = { transform.position, degrees, transform.scale };
		for( int i = 0; i < 3; ++i )
		{
			const float axes[3] = { values[i].x, values[i].y, values[i].z };
			for( int axis = 0; axis < 3; ++axis )
			{
				baked[i].curves[axis]->keys.push_back( AnimationClip::Key{ time, axes[axis], AnimationClip::Key::kLinear } );
			}
		}

		if( time >= stop )
			break;
	}

	for( AnimationClip::Channel& channel : baked )
	{
		outLayer.channels.push_back( std::move( channel ) );
	}
}

// Note: A bone with plain parts keeps its curves as they are, and any other one is baked
AnimationClip::Layer ConvertLayer( const FbxLayer& fbxLayer, const std::vector<FbxModel>& models, i64 start, i64 stop, double frameRate )
{
	AnimationClip::Layer layer;
	layer.name = fbxLayer.name;

	std::map<u32, std::vector<const FbxChannel*>> channelsOfBone;
	for( const FbxChannel& channel : fbxLayer.channels )
	{
		AnimationClip::Target target;
		if( channel.curves.bone < models.size() && GetTarget( channel.property, target ) )
		{
			channelsOfBone[channel.curves.bone].push_back( &channel );
		}
	}

	for( const auto& [bone, channels] : channelsOfBone )
	{
		const TransformParts& parts = models[bone].parts;
		if( !parts.IsPlain() )
		{
			BakeBone( bone, parts, channels, start, stop, frameRate, layer );
			continue;
		}

		for( const FbxChannel* fbxChannel : channels )
		{
			AnimationClip::Channel channel = fbxChannel->curves;
			GetTarget( fbxChannel->property, channel.target );
			channel.rotationOrder = parts.rotationOrder;
			layer.channels.push_back( std::move( channel ) );
		}
	}
	return layer;
}

// Note: -1 for any other property
int GetCurveAxis( std::string_view property )
{
	if( property == "d|X" )
		return 0;
	if( property == "d|Y" )
		return 1;
	if( property == "d|Z" )
		return 2;
	return -1;
}

// Note: Returns false when the curves don't move a model
bool ReadChannel( const ImportedScene& scene, const FbxNode& curveNode, FbxChannel& outChannel )
{
	const i64 id = GetObjectId( curveNode );
	for( const Connection& connection : scene.connections )
	{
		if( connection.child == id && connection.kind == "OP" && scene.FindBone( connection.parent ) != ModelSource::kNoIndex )
		{
			outChannel.curves.bone = scene.FindBone( connection.parent );
			outChannel.property    = connection.property;
		}
	}
	if( outChannel.curves.bone == AnimationClip::Channel::kNoBone )
		return false;

	const PropertyReader properties( curveNode, nullptr );
	outChannel.curves.defaultValue.x = static_cast<float>( properties.GetNumber( "d|X", 0.0 ) );
	outChannel.curves.defaultValue.y = static_cast<float>( properties.GetNumber( "d|Y", 0.0 ) );
	outChannel.curves.defaultValue.z = static_cast<float>( properties.GetNumber( "d|Z", 0.0 ) );
	for( const Connection& connection : scene.connections )
	{
		const FbxNode* curve = connection.parent == id && connection.kind == "OP" ? scene.FindObject( connection.child, "AnimationCurve" ) : nullptr;
		const int      axis  = GetCurveAxis( connection.property );
		if( curve != nullptr && axis >= 0 )
		{
			outChannel.curves.curves[axis] = ReadCurve( *curve );
		}
	}
	return true;
}

// Note: Only reads the curves for the translation, rotation and scale of the models
void ReadAnimations( const ImportedScene& scene, ModelSource& source )
{
	const FbxNode* stackTemplate = FindTemplate( *scene.document, "AnimationStack" );
	for( const FbxNode& object : scene.objectList->children )
	{
		if( object.name != "AnimationStack" )
			continue;

		const PropertyReader properties( object, stackTemplate );
		AnimationClip        clip;
		clip.name  = GetObjectName( object );
		clip.start = properties.GetInteger( "LocalStart", 0 );
		clip.stop  = properties.GetInteger( "LocalStop", 0 );

		clip.groundSpeed = static_cast<float>( properties.GetNumber( kGroundSpeedName, 0.0 ) );
		for( size_t i = 0; properties.Find( GetMarkName( i ) ) != nullptr; ++i )
		{
			clip.marks.push_back( { properties.GetText( GetMarkName( i ) ), properties.GetInteger( GetMarkTimeName( i ), clip.start ) } );
		}

		for( const FbxNode* layer : scene.FindChildren( object, "AnimationLayer" ) )
		{
			FbxLayer fbxLayer;
			fbxLayer.name = GetObjectName( *layer );
			for( const FbxNode* curveNode : scene.FindChildren( *layer, "AnimationCurveNode" ) )
			{
				FbxChannel channel;
				if( ReadChannel( scene, *curveNode, channel ) )
				{
					fbxLayer.channels.push_back( std::move( channel ) );
				}
			}
			clip.layers.push_back( ConvertLayer( fbxLayer, scene.models, clip.start, clip.stop, source.animationLib.frameRate ) );
		}
		source.animationLib.clips.push_back( std::move( clip ) );
	}
}

void ReadMaterials( const ImportedScene& scene, ModelSource& source )
{
	const FbxNode* materialTemplate = FindTemplate( *scene.document, "Material" );
	for( const FbxNode& object : scene.objectList->children )
	{
		if( object.name == "Material" )
		{
			source.materials.push_back( ReadMaterial( scene, object, materialTemplate ) );
		}
	}
}

// Note: Makes a bone from every model. Their parents are found once all of them exist
void ReadModels( ImportedScene& scene, ModelSource& source )
{
	const FbxNode* modelTemplate = FindTemplate( *scene.document, "Model" );
	for( const FbxNode& object : scene.objectList->children )
	{
		if( object.name != "Model" )
			continue;

		const PropertyReader properties( object, modelTemplate );
		FbxModel&            model = scene.models.emplace_back();
		model.parts                = ReadTransformParts( properties );
		model.geometricMatrix      = GetGeometricMatrix( properties );

		const bool bJoint                        = object.properties.size() > 2 && object.properties[2].bytes == "LimbNode";
		scene.boneOfModel[GetObjectId( object )] = source.AddBone( GetObjectName( object ), ModelSource::kNoIndex, GetScaledTransformFromMatrix44( model.parts.ToMatrix44() ), bJoint );
	}

	for( const Connection& connection : scene.connections )
	{
		const auto child  = scene.objects.find( connection.child );
		const u32  parent = scene.FindBone( connection.parent );
		if( connection.kind != "OO" || child == scene.objects.end() || parent == ModelSource::kNoIndex )
			continue;

		const FbxNode& object = *child->second;
		if( object.name == "Model" )
		{
			source.skeleton.bones[scene.FindBone( connection.child )].parent = parent;
		}
		else if( object.name == "Material" )
		{
			scene.models[parent].materialSlots.push_back( GetObjectName( object ) );
		}
		else if( object.name == "Geometry" )
		{
			scene.models[parent].geometry = &object;
		}
	}
}

// Note: The geometric transform is applied to the geometry, in the space of its bone
bool ReadMeshes( ImportedScene& scene, ModelSource& source, std::string_view path )
{
	for( u32 bone = 0; bone < scene.models.size(); ++bone )
	{
		const FbxModel& model = scene.models[bone];
		if( model.geometry == nullptr || model.geometry->properties.size() < 3 || model.geometry->properties[2].bytes != "Mesh" )
			continue;

		ModelSource::Mesh mesh;
		mesh.name = source.skeleton.bones[bone].name;
		mesh.bone = bone;
		std::string error;
		if( !ReadGeometry( *model.geometry, model.materialSlots, mesh.geometry, error ) )
		{
			GAIA_ERROR( "FbxFile: {}: the geometry of {} can't be read, {}", path, mesh.name, error );
			return false;
		}
		if( !model.geometricMatrix.IsIdentity() )
		{
			mesh.geometry.Transform( model.geometricMatrix );
		}

		scene.meshOfGeometry[GetObjectId( *model.geometry )] = static_cast<u32>( source.meshes.size() );
		source.meshes.push_back( std::move( mesh ) );
	}
	return true;
}
} // namespace

bool FbxFile::Import( std::string_view path, ModelSource& outSource )
{
	outSource = ModelSource();

	FbxDocument document;
	if( !FbxDocument::Read( path, document ) || !FromDocument( document, outSource, path ) )
		return false;

	outSource.SortBones();
	return true;
}

bool FbxFile::FromDocument( const FbxDocument& document, ModelSource& outSource, std::string_view path )
{
	outSource = ModelSource();

	const FbxNode* objectList = document.FindNode( "Objects" );
	if( objectList == nullptr )
	{
		GAIA_ERROR( "FbxFile: {} has no objects", path );
		return false;
	}

	ImportedScene scene;
	scene.document    = &document;
	scene.objectList  = objectList;
	scene.connections = ReadConnections( document );
	for( const FbxNode& object : objectList->children )
	{
		scene.objects[GetObjectId( object )] = &object;
	}

	ModelSource source;
	source.skeleton.rootMatrix    = GetFileToModel( document );
	source.animationLib.frameRate = GetFrameRate( document );
	ReadMaterials( scene, source );
	ReadModels( scene, source );
	if( !ReadMeshes( scene, source, path ) )
		return false;

	if( source.IsEmpty() )
	{
		GAIA_ERROR( "FbxFile: no polygons found in {}", path );
		return false;
	}

	ReadSkins( scene, source );
	ReadBindPose( scene, source );
	ReadAnimations( scene, source );

	outSource = std::move( source );
	return true;
}

bool FbxFile::Import( std::string_view path, ModelDefinition& outDefinition, ModelDrawData& outDrawData )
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

namespace
{
// Note: The fixed creation time that Blender writes, with the file id and footer code that go with it
const std::string            kCreationTime = "1970-01-01 10:00:00:000";
constexpr std::array<u8, 16> kFileId       = { 0x28, 0xb3, 0x2a, 0xeb, 0xb6, 0x24, 0xcc, 0xc2, 0xbf, 0xc8, 0xb0, 0x2a, 0xa9, 0x2b, 0xfc, 0xf1 };
constexpr std::array<u8, 16> kFooterCode   = { 0xfa, 0xbc, 0xab, 0x09, 0xd0, 0xc8, 0xd4, 0x66, 0xb1, 0x76, 0xfb, 0x83, 0x1c, 0xf7, 0x26, 0x7e };

FbxNode MakeNode( std::string_view name, std::vector<FbxProperty> properties )
{
	FbxNode node;
	node.name       = std::string( name );
	node.properties = std::move( properties );
	return node;
}

// Note: Ends with an empty record even without children, as the FBX SDK does for objects and lists
FbxNode MakeBlock( std::string_view name, std::vector<FbxProperty> properties, std::vector<FbxNode> children )
{
	FbxNode node             = MakeNode( name, std::move( properties ) );
	node.children            = std::move( children );
	node.bEndsWithNullRecord = true;
	return node;
}

// Note: Short arrays aren't compressed, as the FBX SDK does
FbxNode MakeArrayNode( std::string_view name, FbxProperty values )
{
	values.bCompressed = values.GetArrayLength() > 16;
	return MakeNode( name, { std::move( values ) } );
}

FbxProperty MakeDoubleArray( std::vector<double> values )
{
	FbxProperty property;
	property.type    = FbxProperty::Type::DoubleArray;
	property.doubles = std::move( values );
	return property;
}

FbxProperty MakeFloatArray( std::vector<float> values )
{
	FbxProperty property;
	property.type   = FbxProperty::Type::FloatArray;
	property.floats = std::move( values );
	return property;
}

FbxProperty MakeInt32Array( std::vector<i32> values )
{
	FbxProperty property;
	property.type   = FbxProperty::Type::Int32Array;
	property.int32s = std::move( values );
	return property;
}

FbxProperty MakeInt64Array( std::vector<i64> values )
{
	FbxProperty property;
	property.type   = FbxProperty::Type::Int64Array;
	property.int64s = std::move( values );
	return property;
}

// Note: Column by column, like ReadMatrix
FbxProperty MakeMatrixArray( const Matrix44& matrix )
{
	std::vector<double> values;
	for( int column = 0; column < 4; ++column )
	{
		values.insert( values.end(), { matrix.col[column].x, matrix.col[column].y, matrix.col[column].z, matrix.col[column].w } );
	}
	return MakeDoubleArray( std::move( values ) );
}

// Note: An entry of Properties70: its name, type, label and flags, and then its values
FbxNode MakeP( std::string_view name, std::string_view type, std::string_view label, std::string_view flags, std::vector<FbxProperty> values )
{
	std::vector<FbxProperty> properties = { FbxProperty::MakeString( name ), FbxProperty::MakeString( type ), FbxProperty::MakeString( label ), FbxProperty::MakeString( flags ) };
	properties.insert( properties.end(), values.begin(), values.end() );
	return MakeNode( "P", std::move( properties ) );
}

FbxNode MakeVec3P( std::string_view name, std::string_view type, std::string_view label, std::string_view flags, const Vec3& value )
{
	return MakeP( name, type, label, flags, { FbxProperty::MakeDouble( value.x ), FbxProperty::MakeDouble( value.y ), FbxProperty::MakeDouble( value.z ) } );
}

// The objects and connections of the document. Each object gets its own id
struct FbxScene
{
	std::vector<FbxNode> objects;
	std::vector<FbxNode> connections;
	i64                  nextId = 1000;

	i64 Add( std::string_view type, const std::string& name, std::string_view className, std::string_view subClass, std::vector<FbxNode> children )
	{
		const i64 id = nextId++;
		objects.push_back( MakeBlock( type, { FbxProperty::MakeInt64( id ), FbxProperty::MakeString( name + kNameSeparator + std::string( className ) ), FbxProperty::MakeString( subClass ) }, std::move( children ) ) );
		return id;
	}

	void Connect( i64 child, i64 parent ) { connections.push_back( MakeNode( "C", { FbxProperty::MakeString( "OO" ), FbxProperty::MakeInt64( child ), FbxProperty::MakeInt64( parent ) } ) ); }

	void ConnectProperty( i64 child, i64 parent, std::string_view property )
	{
		connections.push_back( MakeNode( "C", { FbxProperty::MakeString( "OP" ), FbxProperty::MakeInt64( child ), FbxProperty::MakeInt64( parent ), FbxProperty::MakeString( property ) } ) );
	}
};

// Note: The opposite of GetFileToModel. Each engine axis uses the file axis with the largest value in its row
FbxNode MakeGlobalSettings( const ModelSource& source )
{
	const Matrix44& root = source.skeleton.rootMatrix;
	int             fileAxes[3];
	float           signs[3];
	float           sizes[3];
	for( int row = 0; row < 3; ++row )
	{
		fileAxes[row] = 0;
		for( int column = 1; column < 3; ++column )
		{
			fileAxes[row] = fabsf( root.Get( column, row ) ) > fabsf( root.Get( fileAxes[row], row ) ) ? column : fileAxes[row];
		}
		const float value = root.Get( fileAxes[row], row );
		signs[row]        = value < 0.0f ? -1.0f : 1.0f;
		sizes[row]        = fabsf( value );
	}

	// Note: If two engine axes use the same file axis, it keeps the file's own axes
	const bool  bSwap  = fileAxes[0] != fileAxes[1] && fileAxes[1] != fileAxes[2] && fileAxes[0] != fileAxes[2];
	const float meters = ( sizes[0] + sizes[1] + sizes[2] ) / 3.0f;
	bool        bExact = bSwap && meters > 0.0f && root.col[3] == Vec4( 0.0f, 0.0f, 0.0f, 1.0f );
	for( int row = 0; row < 3 && bExact; ++row )
	{
		bExact = fabsf( sizes[row] - meters ) <= meters * 1e-5f;
		for( int column = 0; column < 3 && bExact; ++column )
		{
			bExact = column == fileAxes[row] || fabsf( root.Get( column, row ) ) <= meters * 1e-5f;
		}
	}
	if( !bExact )
	{
		GAIA_WARN( "FbxFile: the root matrix isn't an axis swap and a scale, only its axes and size are written" );
	}
	if( !bSwap )
	{
		fileAxes[0] = 0;
		fileAxes[1] = 1;
		fileAxes[2] = 2;
		signs[0] = signs[1] = signs[2] = 1.0f;
	}
	const double unitScale = meters > 0.0f ? meters * 100.0 : 1.0;

	// Note: Uses the first TimeMode with this frame rate, or a custom one
	const double frameRate = source.animationLib.frameRate;
	int          timeMode  = 14;
	for( int mode = static_cast<int>( std::size( kTimeModeRates ) ) - 1; mode >= 1; --mode )
	{
		timeMode = kTimeModeRates[mode] == frameRate ? mode : timeMode;
	}

	const std::vector<AnimationClip>& clips = source.animationLib.clips;
	const i64                         start = clips.empty() ? 0 : clips[0].start;
	const i64                         stop  = clips.empty() ? 0 : clips[0].stop;
	auto                              axis  = []( std::string_view name, i32 value ) { return MakeP( name, "int", "Integer", "", { FbxProperty::MakeInt32( value ) } ); };

	std::vector<FbxNode> properties = { axis( "UpAxis", fileAxes[1] ),
	                                    axis( "UpAxisSign", static_cast<i32>( signs[1] ) ),
	                                    axis( "FrontAxis", fileAxes[2] ),
	                                    axis( "FrontAxisSign", static_cast<i32>( signs[2] ) ),
	                                    axis( "CoordAxis", fileAxes[0] ),
	                                    axis( "CoordAxisSign", static_cast<i32>( signs[0] ) ),
	                                    axis( "OriginalUpAxis", fileAxes[1] ),
	                                    axis( "OriginalUpAxisSign", static_cast<i32>( signs[1] ) ),
	                                    MakeP( "UnitScaleFactor", "double", "Number", "", { FbxProperty::MakeDouble( unitScale ) } ),
	                                    MakeP( "OriginalUnitScaleFactor", "double", "Number", "", { FbxProperty::MakeDouble( unitScale ) } ),
	                                    MakeP( "TimeMode", "enum", "", "", { FbxProperty::MakeInt32( timeMode ) } ),
	                                    MakeP( "TimeSpanStart", "KTime", "Time", "", { FbxProperty::MakeInt64( start ) } ),
	                                    MakeP( "TimeSpanStop", "KTime", "Time", "", { FbxProperty::MakeInt64( stop ) } ),
	                                    MakeP( "CustomFrameRate", "double", "Number", "", { FbxProperty::MakeDouble( timeMode == 14 ? frameRate : -1.0 ) } ) };
	return MakeBlock( "GlobalSettings", {}, { MakeNode( "Version", { FbxProperty::MakeInt32( 1000 ) } ), MakeBlock( "Properties70", {}, std::move( properties ) ) } );
}

// Note: Each bone uses the order of its first rotation channel, and its other channels are converted to it
std::vector<EulerOrder> GetRotationOrders( const ModelSource& source )
{
	std::vector<EulerOrder> orders( source.GetBoneCount(), EulerOrder::XYZ );
	std::vector<bool>       bFound( source.GetBoneCount(), false );
	for( const AnimationClip& clip : source.animationLib.clips )
	{
		for( const AnimationClip::Layer& layer : clip.layers )
		{
			for( const AnimationClip::Channel& channel : layer.channels )
			{
				if( channel.target == AnimationClip::Target::Rotation && channel.bone < orders.size() && !bFound[channel.bone] )
				{
					orders[channel.bone] = channel.rotationOrder;
					bFound[channel.bone] = true;
				}
			}
		}
	}
	return orders;
}

// Note: A bone with a mesh is a Mesh model, a joint is a LimbNode with a skeleton attribute, and the rest are Null
std::vector<i64> WriteModels( const ModelSource& source, const std::vector<EulerOrder>& orders, FbxScene& scene )
{
	std::vector<i64> modelIds;
	for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
	{
		const BoneData&  data   = source.skeleton.bones[bone];
		const bool       bJoint = source.bones[bone].bJoint;
		const bool       bMesh  = std::any_of( source.meshes.begin(), source.meshes.end(), [bone]( const ModelSource::Mesh& mesh ) { return mesh.bone == bone; } );
		const EulerOrder order  = orders[bone];

		std::vector<FbxNode> properties;
		if( order != EulerOrder::XYZ )
		{
			properties.push_back( MakeP( "RotationOrder", "enum", "", "", { FbxProperty::MakeInt32( static_cast<i32>( order ) ) } ) );
		}
		// Note: The scale and rotation of the parent apply to the child as a whole matrix, as in the engine
		properties.push_back( MakeP( "InheritType", "enum", "", "", { FbxProperty::MakeInt32( 1 ) } ) );
		if( !bMesh )
		{
			properties.push_back( MakeP( "DefaultAttributeIndex", "int", "Integer", "", { FbxProperty::MakeInt32( 0 ) } ) );
		}
		properties.push_back( MakeVec3P( "Lcl Translation", "Lcl Translation", "", "A", data.defaultTransform.position ) );
		properties.push_back( MakeVec3P( "Lcl Rotation", "Lcl Rotation", "", "A", GetEulerFromQuat( data.defaultTransform.rotation, order ) ) );
		properties.push_back( MakeVec3P( "Lcl Scaling", "Lcl Scaling", "", "A", data.defaultTransform.scale ) );

		const char* subClass = "Null";
		if( bJoint )
		{
			subClass = "LimbNode";
		}
		else if( bMesh )
		{
			subClass = "Mesh";
		}
		modelIds.push_back( scene.Add( "Model", data.name, "Model", subClass, { MakeNode( "Version", { FbxProperty::MakeInt32( 232 ) } ), MakeBlock( "Properties70", {}, std::move( properties ) ) } ) );

		// Note: Programs like Blender use this attribute to tell bones from groups
		if( !bMesh )
		{
			const i64 attributeId = scene.Add( "NodeAttribute", "", "NodeAttribute", bJoint ? "LimbNode" : "Null", { MakeNode( "TypeFlags", { FbxProperty::MakeString( bJoint ? "Skeleton" : "Null" ) } ) } );
			scene.Connect( attributeId, modelIds.back() );
		}
	}

	for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
	{
		const u32 parent = source.skeleton.bones[bone].parent;
		scene.Connect( modelIds[bone], parent < modelIds.size() ? modelIds[parent] : 0 );
	}
	return modelIds;
}

// Note: The textures that share a file share the object too
i64 FindOrAddTexture( const std::string& textureName, std::unordered_map<std::string, i64>& textureIds, FbxScene& scene )
{
	const u64         slash    = textureName.find_last_of( "/\\" );
	const std::string fileName = slash == std::string::npos ? textureName : textureName.substr( slash + 1 );
	if( const auto textureIt = textureIds.find( fileName ); textureIt != textureIds.end() )
		return textureIt->second;

	auto      text    = []( std::string_view name, const std::string& value ) { return MakeNode( name, { FbxProperty::MakeString( value ) } ); };
	const i64 videoId = scene.Add( "Video", fileName, "Video", "Clip", { text( "Type", "Clip" ), text( "Filename", fileName ), text( "RelativeFilename", fileName ) } );
	const i64 id      = scene.Add( "Texture", fileName, "Texture", "", { text( "Type", "TextureVideoClip" ), text( "TextureName", fileName + kNameSeparator + "Texture" ), text( "Media", fileName + kNameSeparator + "Video" ), text( "FileName", fileName ), text( "RelativeFilename", fileName ) } );
	scene.Connect( videoId, id );
	textureIds[fileName] = id;
	return id;
}

// Note: FBX materials are Phong, without roughness, metallic, two-sided or shader. A material that isn't in the model, like one of a .mtl
// library, is written with its name and default values
i64 WriteMaterial( const ModelSource& source, const std::string& name, std::unordered_map<std::string, i64>& textureIds, FbxScene& scene )
{
	MaterialData material;
	material.name = name;
	if( const MaterialData* found = source.FindMaterial( name ) )
	{
		material = *found;
	}

	// Note: A connected texture replaces the emissive color, so the strength of the color goes in the factor
	const Color  emissive       = material.emissiveColor.has_value() || !material.emissiveTexture.empty() ? material.GetEmissiveColor() : Color::V_Black;
	const bool   bTexture       = !material.emissiveTexture.empty();
	const Vec3   emissiveColor  = bTexture ? Vec3::V_One : Vec3( emissive.r, emissive.g, emissive.b );
	const double emissiveFactor = bTexture ? ( emissive.r + emissive.g + emissive.b ) / 3.0 : 1.0;

	std::vector<FbxNode> properties = { MakeP( "ShadingModel", "KString", "", "", { FbxProperty::MakeString( "phong" ) } ),
	                                    MakeVec3P( "DiffuseColor", "Color", "", "A", Vec3( material.diffuseColor.r, material.diffuseColor.g, material.diffuseColor.b ) ),
	                                    MakeP( "DiffuseFactor", "Number", "", "A", { FbxProperty::MakeDouble( 1.0 ) } ),
	                                    MakeVec3P( "EmissiveColor", "Color", "", "A", emissiveColor ),
	                                    MakeP( "EmissiveFactor", "Number", "", "A", { FbxProperty::MakeDouble( emissiveFactor ) } ),
	                                    MakeP( "ShininessExponent", "Number", "", "A", { FbxProperty::MakeDouble( material.shininess ) } ) };
	const i64            id         = scene.Add( "Material", name, "Material", "", { MakeNode( "Version", { FbxProperty::MakeInt32( 102 ) } ), MakeNode( "ShadingModel", { FbxProperty::MakeString( "phong" ) } ), MakeNode( "MultiLayer", { FbxProperty::MakeInt32( 0 ) } ), MakeBlock( "Properties70", {}, std::move( properties ) ) } );

	const std::pair<const std::string*, const char*> textures[] = { { &material.diffuseTexture, "DiffuseColor" }, { &material.opacityTexture, "TransparentColor" }, { &material.emissiveTexture, "EmissiveColor" }, { &material.normalTexture, "NormalMap" } };
	for( const auto& [texture, property] : textures )
	{
		if( !texture->empty() )
		{
			scene.ConnectProperty( FindOrAddTexture( *texture, textureIds, scene ), id, property );
		}
	}
	return id;
}

// Note: Normals and UVs have an index per vertex of each polygon. A vertex without one uses the first
FbxNode WriteGeometryLayers( const PolygonMesh& mesh, const std::vector<i32>& materialIndices, std::vector<FbxNode>& children )
{
	auto element = []( std::string_view name, i32 version, std::string_view elementName, std::string_view mapping, std::string_view reference, std::vector<FbxNode> arrays ) {
		std::vector<FbxNode> elementChildren = { MakeNode( "Version", { FbxProperty::MakeInt32( version ) } ), MakeNode( "Name", { FbxProperty::MakeString( elementName ) } ), MakeNode( "MappingInformationType", { FbxProperty::MakeString( mapping ) } ), MakeNode( "ReferenceInformationType", { FbxProperty::MakeString( reference ) } ) };
		elementChildren.insert( elementChildren.end(), arrays.begin(), arrays.end() );
		return MakeBlock( name, { FbxProperty::MakeInt32( 0 ) }, std::move( elementChildren ) );
	};

	std::vector<std::string> elements;
	if( !mesh.normals.empty() )
	{
		std::vector<double> normals;
		std::vector<i32>    indices;
		for( const Vec3& normal : mesh.normals )
		{
			normals.insert( normals.end(), { normal.x, normal.y, normal.z } );
		}
		for( const Polygon& polygon : mesh.polygons )
		{
			for( u32 i = 0; i < polygon.vertexCount; ++i )
			{
				const u32 index = mesh.vertices[polygon.firstVertex + i].normal;
				indices.push_back( index < mesh.normals.size() ? static_cast<i32>( index ) : 0 );
			}
		}
		children.push_back( element( "LayerElementNormal", 102, "", "ByPolygonVertex", "IndexToDirect", { MakeArrayNode( "Normals", MakeDoubleArray( std::move( normals ) ) ), MakeArrayNode( "NormalsIndex", MakeInt32Array( std::move( indices ) ) ) } ) );
		elements.push_back( "LayerElementNormal" );
	}

	if( !mesh.uvs.empty() )
	{
		std::vector<double> uvs;
		std::vector<i32>    indices;
		for( const Vec2& uv : mesh.uvs )
		{
			uvs.insert( uvs.end(), { uv.x, uv.y } );
		}
		for( const Polygon& polygon : mesh.polygons )
		{
			for( u32 i = 0; i < polygon.vertexCount; ++i )
			{
				const u32 index = mesh.vertices[polygon.firstVertex + i].uv;
				indices.push_back( index < mesh.uvs.size() ? static_cast<i32>( index ) : 0 );
			}
		}
		children.push_back( element( "LayerElementUV", 101, "UVChannel_1", "ByPolygonVertex", "IndexToDirect", { MakeArrayNode( "UV", MakeDoubleArray( std::move( uvs ) ) ), MakeArrayNode( "UVIndex", MakeInt32Array( std::move( indices ) ) ) } ) );
		elements.push_back( "LayerElementUV" );
	}

	if( !materialIndices.empty() )
	{
		children.push_back( element( "LayerElementMaterial", 101, "", "ByPolygon", "IndexToDirect", { MakeArrayNode( "Materials", MakeInt32Array( materialIndices ) ) } ) );
		elements.push_back( "LayerElementMaterial" );
	}

	std::vector<FbxNode> layer = { MakeNode( "Version", { FbxProperty::MakeInt32( 100 ) } ) };
	for( const std::string& name : elements )
	{
		layer.push_back( MakeBlock( "LayerElement", {}, { MakeNode( "Type", { FbxProperty::MakeString( name ) } ), MakeNode( "TypedIndex", { FbxProperty::MakeInt32( 0 ) } ) } ) );
	}
	return MakeBlock( "Layer", { FbxProperty::MakeInt32( 0 ) }, std::move( layer ) );
}

// Note: The last index of each polygon is negative. The edges have each side once, as the vertex where it starts
std::vector<FbxNode> WriteGeometry( const PolygonMesh& mesh, const std::vector<i32>& materialIndices )
{
	std::vector<double> positions;
	for( const Vec3& position : mesh.positions )
	{
		positions.insert( positions.end(), { position.x, position.y, position.z } );
	}

	std::vector<i32>        indices;
	std::vector<i32>        edges;
	std::unordered_set<u64> seen;
	for( const Polygon& polygon : mesh.polygons )
	{
		for( u32 i = 0; i < polygon.vertexCount; ++i )
		{
			const u32 from = mesh.vertices[polygon.firstVertex + i].position;
			const u32 to   = mesh.vertices[polygon.firstVertex + ( i + 1 ) % polygon.vertexCount].position;
			if( seen.insert( ( static_cast<u64>( Min( from, to ) ) << 32 ) | Max( from, to ) ).second )
			{
				edges.push_back( static_cast<i32>( indices.size() ) );
			}
			indices.push_back( i + 1 == polygon.vertexCount ? ~static_cast<i32>( from ) : static_cast<i32>( from ) );
		}
	}

	std::vector<FbxNode> children = { MakeArrayNode( "Vertices", MakeDoubleArray( std::move( positions ) ) ), MakeArrayNode( "PolygonVertexIndex", MakeInt32Array( std::move( indices ) ) ), MakeArrayNode( "Edges", MakeInt32Array( std::move( edges ) ) ), MakeNode( "GeometryVersion", { FbxProperty::MakeInt32( 124 ) } ) };
	FbxNode              layer    = WriteGeometryLayers( mesh, materialIndices, children );
	children.push_back( std::move( layer ) );
	return children;
}

// Note: The first mesh of a bone goes in the bone's model, and the others in a new model under it. Returns the geometry of each mesh
std::vector<i64> WriteMeshes( const ModelSource& source, const std::vector<i64>& modelIds, FbxScene& scene )
{
	std::unordered_map<std::string, i64> materialIds;
	std::unordered_map<std::string, i64> textureIds;
	std::vector<bool>                    bCarries( modelIds.size(), false );
	std::vector<i64>                     geometryIds;
	for( const ModelSource::Mesh& mesh : source.meshes )
	{
		i64 modelId = 0;
		if( mesh.bone < modelIds.size() && !bCarries[mesh.bone] )
		{
			modelId             = modelIds[mesh.bone];
			bCarries[mesh.bone] = true;
		}
		else
		{
			std::vector<FbxNode> properties = { MakeP( "InheritType", "enum", "", "", { FbxProperty::MakeInt32( 1 ) } ) };
			modelId                         = scene.Add( "Model", mesh.name, "Model", "Mesh", { MakeNode( "Version", { FbxProperty::MakeInt32( 232 ) } ), MakeBlock( "Properties70", {}, std::move( properties ) ) } );
			scene.Connect( modelId, mesh.bone < modelIds.size() ? modelIds[mesh.bone] : 0 );
		}

		// Note: The material index of a polygon counts the materials in the order they are connected. Without a material it is -1, which reads back
		// as the first one when the mesh has others
		std::vector<std::string> slots = mesh.geometry.GetMaterialSlots();
		std::erase( slots, std::string() );
		for( const std::string& slot : slots )
		{
			if( !materialIds.contains( slot ) )
			{
				materialIds[slot] = WriteMaterial( source, slot, textureIds, scene );
			}
			scene.Connect( materialIds[slot], modelId );
		}
		std::vector<i32> materialIndices;
		for( const Polygon& polygon : slots.empty() ? std::vector<Polygon>() : mesh.geometry.polygons )
		{
			materialIndices.push_back( IndexOf( slots, polygon.materialSlot ) );
		}

		geometryIds.push_back( scene.Add( "Geometry", "", "Geometry", "Mesh", WriteGeometry( mesh.geometry, materialIndices ) ) );
		scene.Connect( geometryIds.back(), modelId );
	}
	return geometryIds;
}

// Note: Each geometry gets a Skin deformer, with a Cluster for each bone that has the positions it moves
void WriteSkins( const ModelSource& source, const std::vector<i64>& modelIds, const std::vector<i64>& geometryIds, FbxScene& scene )
{
	for( u64 meshIndex = 0; meshIndex < source.meshes.size(); ++meshIndex )
	{
		const ModelSource::Mesh& mesh = source.meshes[meshIndex];
		if( mesh.skin.IsEmpty() )
			continue;

		const i64 skinId = scene.Add( "Deformer", "", "Deformer", "Skin", { MakeNode( "Version", { FbxProperty::MakeInt32( 101 ) } ), MakeNode( "Link_DeformAcuracy", { FbxProperty::MakeDouble( 50.0 ) } ) } );
		scene.Connect( skinId, geometryIds[meshIndex] );

		for( u32 skinBone = 0; skinBone < mesh.skin.bones.size(); ++skinBone )
		{
			std::vector<i32>    indices;
			std::vector<double> weights;
			for( u32 position = 0; position < mesh.geometry.weights.size(); ++position )
			{
				for( const VertexWeight& weight : mesh.geometry.weights[position] )
				{
					if( weight.bone == skinBone )
					{
						indices.push_back( static_cast<i32>( position ) );
						weights.push_back( weight.weight );
					}
				}
			}

			// Note: A bone that moves nothing has no lists, as in the FBX SDK
			const ModelSource::SkinBone& bone     = mesh.skin.bones[skinBone];
			std::vector<FbxNode>         children = { MakeNode( "Version", { FbxProperty::MakeInt32( 100 ) } ), MakeNode( "UserData", { FbxProperty::MakeString( "" ), FbxProperty::MakeString( "" ) } ) };
			if( !indices.empty() )
			{
				children.push_back( MakeArrayNode( "Indexes", MakeInt32Array( std::move( indices ) ) ) );
				children.push_back( MakeArrayNode( "Weights", MakeDoubleArray( std::move( weights ) ) ) );
			}
			children.push_back( MakeArrayNode( "Transform", MakeMatrixArray( bone.meshBindMatrix ) ) );
			children.push_back( MakeArrayNode( "TransformLink", MakeMatrixArray( bone.boneBindMatrix ) ) );

			const i64 clusterId = scene.Add( "Deformer", "", "SubDeformer", "Cluster", std::move( children ) );
			scene.Connect( clusterId, skinId );
			if( bone.bone < modelIds.size() )
			{
				scene.Connect( modelIds[bone.bone], clusterId );
			}
		}
	}
}

void WriteBindPose( const ModelSource& source, const std::vector<i64>& modelIds, FbxScene& scene )
{
	std::vector<FbxNode> poseNodes;
	for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
	{
		if( source.bones[bone].bBound )
		{
			poseNodes.push_back( MakeBlock( "PoseNode", {}, { MakeNode( "Node", { FbxProperty::MakeInt64( modelIds[bone] ) } ), MakeArrayNode( "Matrix", MakeMatrixArray( source.bones[bone].bindMatrix ) ) } ) );
		}
	}
	if( poseNodes.empty() )
		return;

	std::vector<FbxNode> children = { MakeNode( "Type", { FbxProperty::MakeString( "BindPose" ) } ), MakeNode( "Version", { FbxProperty::MakeInt32( 100 ) } ), MakeNode( "NbPoseNodes", { FbxProperty::MakeInt32( static_cast<i32>( poseNodes.size() ) ) } ) };
	children.insert( children.end(), poseNodes.begin(), poseNodes.end() );
	scene.Add( "Pose", "BIND_POSES", "Pose", "BindPose", std::move( children ) );
}

// Note: Converts the channel to another order by sampling it once a frame, with linear keys
AnimationClip::Channel TurnRotation( const AnimationClip::Channel& channel, EulerOrder order, i64 start, i64 stop, double frameRate )
{
	auto turn = [&]( const Vec3& degrees ) { return GetEulerFromMatrix44( GetMatrix44FromEuler( degrees, channel.rotationOrder ), order ); };

	AnimationClip::Channel turned = channel;
	turned.rotationOrder          = order;
	turned.defaultValue           = turn( channel.defaultValue );
	for( std::optional<AnimationClip::Curve>& curve : turned.curves )
	{
		curve = AnimationClip::Curve();
	}

	const i64 ticksPerFrame = Max<i64>( 1, static_cast<i64>( std::llround( static_cast<double>( AnimationClip::kTicksPerSecond ) / Max( frameRate, 1.0 ) ) ) );
	Vec3      previous;
	for( i64 time = start;; time = Min( time + ticksPerFrame, stop ) )
	{
		const Vec3 degrees  = time == start ? turn( channel.Sample( time ) ) : GetNearestTurn( turn( channel.Sample( time ) ), previous );
		previous            = degrees;
		const float axes[3] = { degrees.x, degrees.y, degrees.z };
		for( int axis = 0; axis < 3; ++axis )
		{
			turned.curves[axis]->defaultValue = turned.defaultValue[axis];
			turned.curves[axis]->keys.push_back( AnimationClip::Key{ time, axes[axis], AnimationClip::Key::kLinear } );
		}
		if( time >= stop )
			break;
	}
	return turned;
}

// Note: Keys that share their attributes store them once
FbxNode MakeCurveRuns( const AnimationClip::Curve& curve, std::vector<FbxNode>& children )
{
	std::vector<i32>   flags;
	std::vector<float> data;
	std::vector<i32>   refCounts;
	for( u64 i = 0; i < curve.keys.size(); ++i )
	{
		const AnimationClip::Key& key = curve.keys[i];
		if( i > 0 && key.flags == curve.keys[i - 1].flags && key.data == curve.keys[i - 1].data )
		{
			++refCounts.back();
			continue;
		}
		flags.push_back( key.flags );
		data.insert( data.end(), key.data.begin(), key.data.end() );
		refCounts.push_back( 1 );
	}
	children.push_back( MakeArrayNode( "KeyAttrFlags", MakeInt32Array( std::move( flags ) ) ) );
	children.push_back( MakeArrayNode( "KeyAttrDataFloat", MakeFloatArray( std::move( data ) ) ) );
	return MakeArrayNode( "KeyAttrRefCount", MakeInt32Array( std::move( refCounts ) ) );
}

i64 WriteCurve( const AnimationClip::Curve& curve, FbxScene& scene )
{
	std::vector<i64>   times;
	std::vector<float> values;
	for( const AnimationClip::Key& key : curve.keys )
	{
		times.push_back( key.time );
		values.push_back( key.value );
	}

	std::vector<FbxNode> children  = { MakeNode( "Default", { FbxProperty::MakeDouble( curve.defaultValue ) } ), MakeNode( "KeyVer", { FbxProperty::MakeInt32( 4009 ) } ), MakeArrayNode( "KeyTime", MakeInt64Array( std::move( times ) ) ), MakeArrayNode( "KeyValueFloat", MakeFloatArray( std::move( values ) ) ) };
	FbxNode              refCounts = MakeCurveRuns( curve, children );
	children.push_back( std::move( refCounts ) );
	return scene.Add( "AnimationCurve", "", "AnimCurve", "", std::move( children ) );
}

// Note: Each clip is a stack of layers. Each channel is a curve node for a Lcl property of its model, named T, R or S like in the FBX SDK,
// with a curve for each animated axis
void WriteAnimations( const ModelSource& source, const std::vector<i64>& modelIds, const std::vector<EulerOrder>& orders, FbxScene& scene )
{
	static const char* kProperties[3] = { "Lcl Translation", "Lcl Rotation", "Lcl Scaling" };
	static const char* kNodeNames[3]  = { "T", "R", "S" };
	static const char* kAxes[3]       = { "d|X", "d|Y", "d|Z" };

	// Note: For the properties that aren't part of the format
	constexpr const char* kUserFlag = "U";
	for( const AnimationClip& clip : source.animationLib.clips )
	{
		const auto time = []( std::string_view name, i64 value, std::string_view flags = "" ) { return MakeP( name, "KTime", "Time", flags, { FbxProperty::MakeInt64( value ) } ); };

		std::vector<FbxNode> properties = { time( "LocalStart", clip.start ), time( "LocalStop", clip.stop ), time( "ReferenceStart", clip.start ), time( "ReferenceStop", clip.stop ) };
		if( clip.groundSpeed != 0.0f )
		{
			properties.push_back( MakeP( kGroundSpeedName, "Number", "", kUserFlag, { FbxProperty::MakeDouble( static_cast<double>( clip.groundSpeed ) ) } ) );
		}
		for( size_t i = 0; i < clip.marks.size(); ++i )
		{
			properties.push_back( MakeP( GetMarkName( i ), "KString", "", kUserFlag, { FbxProperty::MakeString( clip.marks[i].name ) } ) );
			properties.push_back( time( GetMarkTimeName( i ), clip.marks[i].time, kUserFlag ) );
		}
		const i64 stackId = scene.Add( "AnimationStack", clip.name, "AnimStack", "", { MakeBlock( "Properties70", {}, std::move( properties ) ) } );
		for( const AnimationClip::Layer& layer : clip.layers )
		{
			const i64 layerId = scene.Add( "AnimationLayer", layer.name, "AnimLayer", "", {} );
			scene.Connect( layerId, stackId );
			for( const AnimationClip::Channel& written : layer.channels )
			{
				const bool bAnimated = std::any_of( written.curves.begin(), written.curves.end(), []( const std::optional<AnimationClip::Curve>& curve ) { return curve.has_value() && !curve->keys.empty(); } );
				if( written.bone >= modelIds.size() || !bAnimated )
					continue;

				const bool                   bTurn   = written.target == AnimationClip::Target::Rotation && written.rotationOrder != orders[written.bone];
				const AnimationClip::Channel channel = bTurn ? TurnRotation( written, orders[written.bone], clip.start, clip.stop, source.animationLib.frameRate ) : written;
				const int                    target  = static_cast<int>( channel.target );

				std::vector<FbxNode> defaults;
				for( int axis = 0; axis < 3; ++axis )
				{
					defaults.push_back( MakeP( kAxes[axis], "Number", "", "A", { FbxProperty::MakeDouble( channel.defaultValue[axis] ) } ) );
				}
				const i64 curveNodeId = scene.Add( "AnimationCurveNode", kNodeNames[target], "AnimCurveNode", "", { MakeBlock( "Properties70", {}, std::move( defaults ) ) } );
				scene.Connect( curveNodeId, layerId );
				scene.ConnectProperty( curveNodeId, modelIds[channel.bone], kProperties[target] );

				for( int axis = 0; axis < 3; ++axis )
				{
					if( channel.curves[axis].has_value() && !channel.curves[axis]->keys.empty() )
					{
						scene.ConnectProperty( WriteCurve( *channel.curves[axis], scene ), curveNodeId, kAxes[axis] );
					}
				}
			}
		}
	}
}

FbxNode MakeHeaderExtension()
{
	auto integer = []( std::string_view name, i32 value ) { return MakeNode( name, { FbxProperty::MakeInt32( value ) } ); };

	// Note: The same time that Blender writes, which the footer code depends on
	const FbxNode timeStamp = MakeBlock( "CreationTimeStamp", {}, { integer( "Version", 1000 ), integer( "Year", 1970 ), integer( "Month", 1 ), integer( "Day", 1 ), integer( "Hour", 10 ), integer( "Minute", 0 ), integer( "Second", 0 ), integer( "Millisecond", 0 ) } );
	return MakeBlock( "FBXHeaderExtension", {}, { integer( "FBXHeaderVersion", 1003 ), integer( "FBXVersion", 7400 ), integer( "EncryptionType", 0 ), timeStamp, MakeNode( "Creator", { FbxProperty::MakeString( "gaia3" ) } ) } );
}

// Note: Counts the objects of each type, in the order they appear
FbxNode MakeDefinitions( const std::vector<FbxNode>& objects )
{
	std::vector<std::pair<std::string, i32>> counts = { { "GlobalSettings", 1 } };
	for( const FbxNode& object : objects )
	{
		auto countIt = std::find_if( counts.begin(), counts.end(), [&object]( const auto& count ) { return count.first == object.name; } );
		if( countIt == counts.end() )
		{
			counts.push_back( { object.name, 0 } );
			countIt = counts.end() - 1;
		}
		++countIt->second;
	}

	std::vector<FbxNode> children = { MakeNode( "Version", { FbxProperty::MakeInt32( 100 ) } ), MakeNode( "Count", { FbxProperty::MakeInt32( static_cast<i32>( objects.size() + 1 ) ) } ) };
	for( const auto& [type, count] : counts )
	{
		children.push_back( MakeBlock( "ObjectType", { FbxProperty::MakeString( type ) }, { MakeNode( "Count", { FbxProperty::MakeInt32( count ) } ) } ) );
	}
	return MakeBlock( "Definitions", {}, std::move( children ) );
}

FbxNode MakeTakes( const ModelSource& source )
{
	std::vector<FbxNode> children = { MakeNode( "Current", { FbxProperty::MakeString( "" ) } ) };
	for( const AnimationClip& clip : source.animationLib.clips )
	{
		const std::vector<FbxProperty> span = { FbxProperty::MakeInt64( clip.start ), FbxProperty::MakeInt64( clip.stop ) };
		children.push_back( MakeBlock( "Take", { FbxProperty::MakeString( clip.name ) }, { MakeNode( "FileName", { FbxProperty::MakeString( clip.name + ".tak" ) } ), MakeNode( "LocalTime", span ), MakeNode( "ReferenceTime", span ) } ) );
	}
	return MakeBlock( "Takes", {}, std::move( children ) );
}
} // namespace

bool FbxFile::Export( std::string_view path, const ModelSource& source )
{
	return ToDocument( source ).Write( path );
}

FbxDocument FbxFile::ToDocument( const ModelSource& source )
{
	FbxScene                      scene;
	const std::vector<EulerOrder> orders      = GetRotationOrders( source );
	const std::vector<i64>        modelIds    = WriteModels( source, orders, scene );
	const std::vector<i64>        geometryIds = WriteMeshes( source, modelIds, scene );
	WriteSkins( source, modelIds, geometryIds, scene );
	WriteBindPose( source, modelIds, scene );
	WriteAnimations( source, modelIds, orders, scene );

	FbxProperty fileId;
	fileId.type  = FbxProperty::Type::Raw;
	fileId.bytes = std::string( kFileId.begin(), kFileId.end() );

	const std::string          activeClip = source.animationLib.clips.empty() ? std::string() : source.animationLib.clips[0].name;
	const std::vector<FbxNode> document   = { MakeBlock( "Properties70", {}, { MakeP( "SourceObject", "object", "", "", {} ), MakeP( "ActiveAnimStackName", "KString", "", "", { FbxProperty::MakeString( activeClip ) } ) } ), MakeNode( "RootNode", { FbxProperty::MakeInt64( 0 ) } ) };

	FbxDocument file;
	file.version    = 7400;
	file.footerCode = kFooterCode;
	file.nodes      = { MakeHeaderExtension(),
	                    MakeNode( "FileId", { fileId } ),
	                    MakeNode( "CreationTime", { FbxProperty::MakeString( kCreationTime ) } ),
	                    MakeNode( "Creator", { FbxProperty::MakeString( "gaia3" ) } ),
	                    MakeGlobalSettings( source ),
	                    MakeBlock( "Documents", {}, { MakeNode( "Count", { FbxProperty::MakeInt32( 1 ) } ), MakeBlock( "Document", { FbxProperty::MakeInt64( scene.nextId++ ), FbxProperty::MakeString( "" ), FbxProperty::MakeString( "Scene" ) }, document ) } ),
	                    MakeBlock( "References", {}, {} ),
	                    MakeDefinitions( scene.objects ),
	                    MakeBlock( "Objects", {}, std::move( scene.objects ) ),
	                    MakeBlock( "Connections", {}, std::move( scene.connections ) ),
	                    MakeTakes( source ) };
	return file;
}
