#include "fbxFile.h"

#include <core/log.h>
#include <gfx/model/utils/fbxDocument.h>
#include <gfx/model/utils/fbxTransformParts.h>
#include <math/mathHelpers.h>
#include <math/matrixTransforms.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <unordered_map>
#include <unordered_set>

namespace
{
// Note: "Body\x00\x01Model" holds the name, a 0 and 1 separator, then the class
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

// Note: Doubles, floats or integers depending on who wrote the file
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

// Note: From the object's Properties70, or else the defaults its Definitions template lists
class PropertyReader
{
public:
	PropertyReader( const FbxNode& object, const FbxNode* objectTemplate )
	    : m_Object( object.FindChild( "Properties70" ) ), m_Template( objectTemplate )
	{
	}

	// Note: Its values start at its fifth property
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

	// Note: Times in ticks would round past 2^53 as doubles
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

// Note: Columns are stored one after the other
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

TransformParts ReadTransformParts( const PropertyReader& properties )
{
	TransformParts parts;
	parts.translation    = properties.GetVec3( "Lcl Translation", Vec3::V_Zero );
	parts.rotation       = properties.GetVec3( "Lcl Rotation", Vec3::V_Zero );
	parts.scaling        = properties.GetVec3( "Lcl Scaling", Vec3::V_One );
	parts.rotationOrder  = static_cast<EulerOrder>( std::clamp( static_cast<int>( properties.GetNumber( "RotationOrder", 0.0 ) ), 0, 5 ) );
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
	return MakeTranslation( properties.GetVec3( "GeometricTranslation", Vec3::V_Zero ) ) * MakeEulerRotation( properties.GetVec3( "GeometricRotation", Vec3::V_Zero ), EulerOrder::XYZ ) * MakeScale( properties.GetVec3( "GeometricScaling", Vec3::V_One ) );
}

bool IsIdentity( const Matrix44& matrix )
{
	for( int column = 0; column < 4; ++column )
	{
		if( !( matrix.col[column] == Matrix44::V_Identity.col[column] ) )
			return false;
	}
	return true;
}

// Note: The frame rate of each of FBX's TimeMode values, 14 is a custom rate
constexpr double kTimeModeRates[] = { 30.0, 120.0, 100.0, 60.0, 50.0, 48.0, 30.0, 29.97, 29.97, 30.0, 25.0, 24.0, 1000.0, 23.976, 0.0, 96.0, 72.0, 59.94 };

// Note: 30 when the file names none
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

// Note: FBX units are centimetres times UnitScaleFactor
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
	const float          metres    = static_cast<float>( properties.GetNumber( "UnitScaleFactor", 1.0 ) ) * 0.01f;

	Matrix44 matrix = MakeScale( Vec3( metres, metres, metres ) );
	if( upAxis >= 0 && upAxis <= 2 && frontAxis >= 0 && frontAxis <= 2 && coordAxis >= 0 && coordAxis <= 2 )
	{
		// Note: Row by row, the engine's X takes the file's coordinate axis, Y its up axis and Z its front axis
		matrix.col[0] = Vec4( 0.0f, 0.0f, 0.0f, 0.0f );
		matrix.col[1] = Vec4( 0.0f, 0.0f, 0.0f, 0.0f );
		matrix.col[2] = Vec4( 0.0f, 0.0f, 0.0f, 0.0f );
		SetElement( matrix, coordAxis, 0, coordSign * metres );
		SetElement( matrix, upAxis, 1, upSign * metres );
		SetElement( matrix, frontAxis, 2, frontSign * metres );
	}

	// Note: Everything is placed in the file through its inverse
	if( !matrix.IsInvertible() )
	{
		GAIA_WARN( "FbxFile: a unit scale of {} or two settings on one axis squash the model flat, using centimetres and the file's own axes", metres * 100.0f );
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

// Note: kNoIndex when the layer doesn't say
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

// Note: A negative index ends a polygon as the bits of the last vertex flipped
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
			// Note: By polygon, or the same for all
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

// Note: The project finds textures by name wherever they are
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
	// Note: Unset when black, so a texture connected later glows as painted
	const Color emissiveColor( emissive.x * emissiveFactor, emissive.y * emissiveFactor, emissive.z * emissiveFactor );
	if( !material.emissiveTexture.empty() || !( emissiveColor == Color::V_Black ) )
	{
		material.emissiveColor = emissiveColor;
	}
	return material;
}

// Note: 16 doubles column after column, identity when the node has none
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

std::vector<i64> FindChildren( const std::vector<Connection>& connections, i64 parent, std::string_view kind = "OO" )
{
	std::vector<i64> children;
	for( const Connection& connection : connections )
	{
		if( connection.parent == parent && connection.kind == kind )
		{
			children.push_back( connection.child );
		}
	}
	return children;
}

// Note: Each cluster is one bone, its positions and weights go into the geometry's weights
void ReadSkins( const FbxNode& objectList, const std::unordered_map<i64, const FbxNode*>& objects, const std::vector<Connection>& connections, const std::unordered_map<i64, u32>& boneOfModel, const std::unordered_map<i64, u32>& meshOfGeometry, ModelAsset& asset )
{
	for( const FbxNode& object : objectList.children )
	{
		if( object.name != "Deformer" || object.properties.size() < 3 || object.properties[2].bytes != "Skin" )
			continue;

		const i64 skinId    = GetObjectId( object );
		u32       meshIndex = ModelAsset::kNoIndex;
		for( const Connection& connection : connections )
		{
			const auto meshIt = meshOfGeometry.find( connection.parent );
			if( connection.child == skinId && connection.kind == "OO" && meshIt != meshOfGeometry.end() )
			{
				meshIndex = meshIt->second;
			}
		}
		if( meshIndex >= asset.meshes.size() )
			continue;

		ModelAsset::Skin skin;
		PolygonMesh&     mesh = asset.meshes[meshIndex].geometry;
		mesh.weights.assign( mesh.positions.size(), {} );
		for( const i64 clusterId : FindChildren( connections, skinId ) )
		{
			const auto clusterIt = objects.find( clusterId );
			if( clusterIt == objects.end() || clusterIt->second->name != "Deformer" )
				continue;

			ModelAsset::SkinBone bone;
			for( const i64 modelId : FindChildren( connections, clusterId ) )
			{
				const auto boneIt = boneOfModel.find( modelId );
				if( boneIt != boneOfModel.end() )
				{
					bone.bone = boneIt->second;
				}
			}
			bone.meshBindMatrix = ReadMatrix( clusterIt->second, "Transform" );
			bone.boneBindMatrix = ReadMatrix( clusterIt->second, "TransformLink" );

			const u32                  boneIndex = static_cast<u32>( skin.bones.size() );
			const std::vector<i32>*    indices   = GetInt32s( clusterIt->second, "Indexes" );
			const std::vector<double>* weights   = GetDoubles( clusterIt->second, "Weights" );
			if( indices != nullptr && weights != nullptr )
			{
				for( u64 i = 0; i < indices->size() && i < weights->size(); ++i )
				{
					const i32 position = ( *indices )[i];
					if( position >= 0 && static_cast<u64>( position ) < mesh.weights.size() )
					{
						mesh.weights[position].push_back( VertexWeight{ boneIndex, static_cast<float>( ( *weights )[i] ) } );
					}
				}
			}
			skin.bones.push_back( bone );
		}
		asset.meshes[meshIndex].skin = std::move( skin );
	}
}

// Note: Only the first bind pose of the file is read
void ReadBindPose( const FbxNode& objectList, const std::unordered_map<i64, u32>& boneOfModel, ModelAsset& asset )
{
	for( const FbxNode& object : objectList.children )
	{
		if( object.name != "Pose" || object.properties.size() < 3 || object.properties[2].bytes != "BindPose" )
			continue;

		for( const FbxNode& entry : object.children )
		{
			const FbxNode* nodeId = entry.FindChild( "Node" );
			if( entry.name != "PoseNode" || nodeId == nullptr || nodeId->properties.empty() )
				continue;

			const auto boneIt = boneOfModel.find( nodeId->properties[0].integer );
			if( boneIt != boneOfModel.end() )
			{
				asset.bones[boneIt->second].bBound     = true;
				asset.bones[boneIt->second].bindMatrix = ReadMatrix( &entry, "Matrix" );
			}
		}
		return;
	}
}

// Note: Key attributes are stored once for each run of keys that share them. FBX's key flags are the ones AnimationClip
// keys use, so they are kept as they are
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

// Note: An AnimationCurveNode on a model's "Lcl Translation", "Lcl Rotation" or "Lcl Scaling", its curves in FBX's parts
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

// Note: Each axis moved by whole turns to the one nearest the angle before, so rotations don't spin the long way
Vec3 UnwrapDegrees( const Vec3& degrees, const Vec3& previous )
{
	float axes[3]   = { degrees.x, degrees.y, degrees.z };
	float before[3] = { previous.x, previous.y, previous.z };
	for( int i = 0; i < 3; ++i )
	{
		axes[i] -= 360.0f * std::round( ( axes[i] - before[i] ) / 360.0f );
	}
	return Vec3( axes[0], axes[1], axes[2] );
}

// Note: Sampled through FBX's formula once a frame from start to stop, one linear key each for position, rotation and scale
void BakeBone( u32 bone, const TransformParts& parts, const std::vector<const FbxChannel*>& channels, i64 start, i64 stop, double frameRate, AnimationClip::Layer& outLayer )
{
	AnimationClip::Channel baked[3];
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

	const i64 ticksPerFrame = std::max<i64>( 1, static_cast<i64>( std::llround( static_cast<double>( AnimationClip::kTicksPerSecond ) / std::max( frameRate, 1.0 ) ) ) );
	Vec3      previousDegrees;
	bool      bFirst = true;
	for( i64 time = start;; time = std::min( time + ticksPerFrame, stop ) )
	{
		TransformParts posed = parts;
		for( const FbxChannel* channel : channels )
		{
			posed.SetPart( channel->property, channel->curves.Sample( time ) );
		}

		const Transform transform = Transform::FromMatrix44( posed.ToMatrix44() );
		Vec3            degrees   = GetEulerDegrees( Transform( Vec3::V_Zero, transform.rotation, Vec3::V_One ).ToMatrix44(), EulerOrder::XYZ );
		degrees                   = bFirst ? degrees : UnwrapDegrees( degrees, previousDegrees );
		previousDegrees           = degrees;
		bFirst                    = false;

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

// Note: A bone with plain parts keeps its curves as they are, any other is baked
AnimationClip::Layer ConvertLayer( const FbxLayer& fbxLayer, const std::vector<TransformParts>& boneParts, i64 start, i64 stop, double frameRate )
{
	AnimationClip::Layer layer;
	layer.name = fbxLayer.name;

	std::map<u32, std::vector<const FbxChannel*>> channelsOfBone;
	for( const FbxChannel& channel : fbxLayer.channels )
	{
		AnimationClip::Target target;
		if( channel.curves.bone < boneParts.size() && GetTarget( channel.property, target ) )
		{
			channelsOfBone[channel.curves.bone].push_back( &channel );
		}
	}

	for( const auto& [bone, channels] : channelsOfBone )
	{
		const TransformParts& parts = boneParts[bone];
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

// Note: Curves on anything but a model's translation, rotation or scaling are dropped
void ReadAnimations( const FbxDocument& document, const FbxNode& objectList, const std::unordered_map<i64, const FbxNode*>& objects, const std::vector<Connection>& connections, const std::unordered_map<i64, u32>& boneOfModel, const std::vector<TransformParts>& boneParts, ModelAsset& asset )
{
	const FbxNode* stackTemplate = FindTemplate( document, "AnimationStack" );
	for( const FbxNode& object : objectList.children )
	{
		if( object.name != "AnimationStack" )
			continue;

		const PropertyReader properties( object, stackTemplate );
		AnimationClip        clip;
		clip.name  = GetObjectName( object );
		clip.start = properties.GetInteger( "LocalStart", 0 );
		clip.stop  = properties.GetInteger( "LocalStop", 0 );

		for( const i64 layerId : FindChildren( connections, GetObjectId( object ) ) )
		{
			const auto layerIt = objects.find( layerId );
			if( layerIt == objects.end() || layerIt->second->name != "AnimationLayer" )
				continue;

			FbxLayer fbxLayer;
			fbxLayer.name = GetObjectName( *layerIt->second );
			for( const i64 curveNodeId : FindChildren( connections, layerId ) )
			{
				const auto curveNodeIt = objects.find( curveNodeId );
				if( curveNodeIt == objects.end() || curveNodeIt->second->name != "AnimationCurveNode" )
					continue;

				FbxChannel channel;
				for( const Connection& connection : connections )
				{
					if( connection.child == curveNodeId && connection.kind == "OP" && boneOfModel.contains( connection.parent ) )
					{
						channel.curves.bone = boneOfModel.at( connection.parent );
						channel.property    = connection.property;
					}
				}
				if( channel.curves.bone == AnimationClip::Channel::kNoBone )
					continue;

				const PropertyReader curveNodeProperties( *curveNodeIt->second, nullptr );
				channel.curves.defaultValue = Vec3( static_cast<float>( curveNodeProperties.GetNumber( "d|X", 0.0 ) ), static_cast<float>( curveNodeProperties.GetNumber( "d|Y", 0.0 ) ), static_cast<float>( curveNodeProperties.GetNumber( "d|Z", 0.0 ) ) );
				for( const Connection& connection : connections )
				{
					const auto curveIt = objects.find( connection.child );
					if( connection.parent != curveNodeId || connection.kind != "OP" || curveIt == objects.end() || curveIt->second->name != "AnimationCurve" )
						continue;

					const int axis = connection.property == "d|X" ? 0 : ( connection.property == "d|Y" ? 1 : ( connection.property == "d|Z" ? 2 : -1 ) );
					if( axis >= 0 )
					{
						channel.curves.curves[axis] = ReadCurve( *curveIt->second );
					}
				}
				fbxLayer.channels.push_back( std::move( channel ) );
			}
			clip.layers.push_back( ConvertLayer( fbxLayer, boneParts, clip.start, clip.stop, asset.animationLib.frameRate ) );
		}
		asset.animationLib.clips.push_back( std::move( clip ) );
	}
}
} // namespace

bool FbxFile::Import( std::string_view path, ModelAsset& outAsset )
{
	outAsset = ModelAsset();

	FbxDocument document;
	if( !FbxDocument::Read( path, document ) )
		return false;

	const FbxNode* objectList = document.FindNode( "Objects" );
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
	const std::vector<Connection> connections      = ReadConnections( document );
	const FbxNode*                modelTemplate    = FindTemplate( document, "Model" );
	const FbxNode*                materialTemplate = FindTemplate( document, "Material" );

	ModelAsset asset;
	asset.skeleton.rootMatrix    = GetFileToModel( document );
	asset.animationLib.frameRate = GetFrameRate( document );

	for( const FbxNode& object : objectList->children )
	{
		if( object.name == "Material" )
		{
			asset.materials.push_back( ReadMaterial( object, materialTemplate, connections, objects ) );
		}
	}

	// Note: Every model becomes a bone, its parent found once all of them are
	std::unordered_map<i64, u32> boneOfModel;
	std::vector<TransformParts>  boneParts;
	std::vector<Matrix44>        geometricMatrices;
	std::vector<i64>             modelIds;
	for( const FbxNode& object : objectList->children )
	{
		if( object.name != "Model" )
			continue;

		const PropertyReader properties( object, modelTemplate );
		const TransformParts parts  = ReadTransformParts( properties );
		const bool           bJoint = object.properties.size() > 2 && object.properties[2].bytes == "LimbNode";
		const u32            bone   = asset.AddBone( GetObjectName( object ), ModelAsset::kNoIndex, Transform::FromMatrix44( parts.ToMatrix44() ), bJoint );
		boneOfModel[GetObjectId( object )] = bone;
		boneParts.push_back( parts );
		geometricMatrices.push_back( GetGeometricMatrix( properties ) );
		modelIds.push_back( GetObjectId( object ) );
	}

	// Note: The geometry's material indices count the model's material connections in order
	std::unordered_map<i64, std::vector<std::string>> slotsOfModel;
	std::unordered_map<i64, i64>                      geometryOfModel;
	for( const Connection& connection : connections )
	{
		const auto childIt  = objects.find( connection.child );
		const auto parentIt = boneOfModel.find( connection.parent );
		if( connection.kind != "OO" || childIt == objects.end() || parentIt == boneOfModel.end() )
			continue;

		const std::string& kind = childIt->second->name;
		if( kind == "Model" && boneOfModel.contains( connection.child ) )
		{
			asset.skeleton.bones[boneOfModel[connection.child]].parent = parentIt->second;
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

	// Note: The geometric transform moves only the geometry, so it is baked into it, in its bone's space
	std::unordered_map<i64, u32> meshOfGeometry;
	for( u32 bone = 0; bone < modelIds.size(); ++bone )
	{
		const auto geometryIt = geometryOfModel.find( modelIds[bone] );
		if( geometryIt == geometryOfModel.end() )
			continue;

		const FbxNode& object = *objects[geometryIt->second];
		if( object.properties.size() < 3 || object.properties[2].bytes != "Mesh" )
			continue;

		ModelAsset::Mesh mesh;
		mesh.name = asset.skeleton.bones[bone].name;
		mesh.bone = bone;
		std::string error;
		if( !ReadGeometry( object, slotsOfModel[modelIds[bone]], mesh.geometry, error ) )
		{
			GAIA_ERROR( "FbxFile: {}: the geometry of {} can't be read, {}", path, mesh.name, error );
			return false;
		}
		if( !IsIdentity( geometricMatrices[bone] ) )
		{
			mesh.geometry.Transform( geometricMatrices[bone] );
		}

		meshOfGeometry[geometryIt->second] = static_cast<u32>( asset.meshes.size() );
		asset.meshes.push_back( std::move( mesh ) );
	}

	if( asset.IsEmpty() )
	{
		GAIA_ERROR( "FbxFile: no polygons found in {}", path );
		return false;
	}

	ReadSkins( *objectList, objects, connections, boneOfModel, meshOfGeometry, asset );
	ReadBindPose( *objectList, boneOfModel, asset );
	ReadAnimations( document, *objectList, objects, connections, boneOfModel, boneParts, asset );

	outAsset = std::move( asset );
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
// Note: Blender's fixed creation time, with the file id and footer code the FBX SDK expects for it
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

// Note: Ends with an empty record even without children, as the FBX SDK writes objects and lists
FbxNode MakeBlock( std::string_view name, std::vector<FbxProperty> properties, std::vector<FbxNode> children )
{
	FbxNode node             = MakeNode( name, std::move( properties ) );
	node.children            = std::move( children );
	node.bEndsWithNullRecord = true;
	return node;
}

// Note: Short arrays stay plain, as the FBX SDK writes them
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

// Note: Column after column, as ReadMatrix reads it
FbxProperty MakeMatrixArray( const Matrix44& matrix )
{
	std::vector<double> values;
	for( int column = 0; column < 4; ++column )
	{
		values.insert( values.end(), { matrix.col[column].x, matrix.col[column].y, matrix.col[column].z, matrix.col[column].w } );
	}
	return MakeDoubleArray( std::move( values ) );
}

// Note: A Properties70 entry: its name, type, label and flags, then its values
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

// Note: Objects and the connections between them as they are made, each object with an id of its own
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

float GetElement( const Matrix44& matrix, int column, int row )
{
	return ( &matrix.col[column].x )[row];
}

// Note: GetFileToModel turned back, each engine axis takes the file axis with the biggest part in its row
FbxNode MakeGlobalSettings( const ModelAsset& asset )
{
	const Matrix44& root = asset.skeleton.rootMatrix;
	int             fileAxes[3];
	float           signs[3];
	float           sizes[3];
	for( int row = 0; row < 3; ++row )
	{
		fileAxes[row] = 0;
		for( int column = 1; column < 3; ++column )
		{
			fileAxes[row] = std::fabs( GetElement( root, column, row ) ) > std::fabs( GetElement( root, fileAxes[row], row ) ) ? column : fileAxes[row];
		}
		const float value = GetElement( root, fileAxes[row], row );
		signs[row]        = value < 0.0f ? -1.0f : 1.0f;
		sizes[row]        = std::fabs( value );
	}

	// Note: Two engine axes on one file axis keep the file's own axes
	const bool bSwap  = fileAxes[0] != fileAxes[1] && fileAxes[1] != fileAxes[2] && fileAxes[0] != fileAxes[2];
	const float metres = ( sizes[0] + sizes[1] + sizes[2] ) / 3.0f;
	bool        bExact = bSwap && metres > 0.0f && root.col[3] == Vec4( 0.0f, 0.0f, 0.0f, 1.0f );
	for( int row = 0; row < 3 && bExact; ++row )
	{
		bExact = std::fabs( sizes[row] - metres ) <= metres * 1e-5f;
		for( int column = 0; column < 3 && bExact; ++column )
		{
			bExact = column == fileAxes[row] || std::fabs( GetElement( root, column, row ) ) <= metres * 1e-5f;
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
	const double unitScale = metres > 0.0f ? metres * 100.0 : 1.0;

	// Note: The first mode with the rate, or a custom one
	const double frameRate = asset.animationLib.frameRate;
	int          timeMode  = 14;
	for( int mode = static_cast<int>( std::size( kTimeModeRates ) ) - 1; mode >= 1; --mode )
	{
		timeMode = kTimeModeRates[mode] == frameRate ? mode : timeMode;
	}

	const std::vector<AnimationClip>& clips = asset.animationLib.clips;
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

// Note: Its first rotation channel's order, the bone's rotation is written in it and other channels are turned to it
std::vector<EulerOrder> GetRotationOrders( const ModelAsset& asset )
{
	std::vector<EulerOrder> orders( asset.GetBoneCount(), EulerOrder::XYZ );
	std::vector<bool>       bFound( asset.GetBoneCount(), false );
	for( const AnimationClip& clip : asset.animationLib.clips )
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

Vec3 GetRotationDegrees( const Quat& rotation, EulerOrder order )
{
	return GetEulerDegrees( Transform( Vec3::V_Zero, rotation, Vec3::V_One ).ToMatrix44(), order );
}

// Note: A bone carrying a mesh is a Mesh model, a joint a LimbNode with a skeleton attribute, the rest Null groups
std::vector<i64> WriteModels( const ModelAsset& asset, const std::vector<EulerOrder>& orders, FbxScene& scene )
{
	std::vector<i64> modelIds;
	for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
	{
		const BoneData&  data   = asset.skeleton.bones[bone];
		const bool       bJoint = asset.bones[bone].bJoint;
		const bool       bMesh  = std::any_of( asset.meshes.begin(), asset.meshes.end(), [bone]( const ModelAsset::Mesh& mesh ) { return mesh.bone == bone; } );
		const EulerOrder order  = orders[bone];

		std::vector<FbxNode> properties;
		if( order != EulerOrder::XYZ )
		{
			properties.push_back( MakeP( "RotationOrder", "enum", "", "", { FbxProperty::MakeInt32( static_cast<i32>( order ) ) } ) );
		}
		// Note: The child's whole matrix under its parent's, as the engine poses it
		properties.push_back( MakeP( "InheritType", "enum", "", "", { FbxProperty::MakeInt32( 1 ) } ) );
		if( !bMesh )
		{
			properties.push_back( MakeP( "DefaultAttributeIndex", "int", "Integer", "", { FbxProperty::MakeInt32( 0 ) } ) );
		}
		properties.push_back( MakeVec3P( "Lcl Translation", "Lcl Translation", "", "A", data.defaultTransform.position ) );
		properties.push_back( MakeVec3P( "Lcl Rotation", "Lcl Rotation", "", "A", GetRotationDegrees( data.defaultTransform.rotation, order ) ) );
		properties.push_back( MakeVec3P( "Lcl Scaling", "Lcl Scaling", "", "A", data.defaultTransform.scale ) );

		const char* subClass = bJoint ? "LimbNode" : ( bMesh ? "Mesh" : "Null" );
		modelIds.push_back( scene.Add( "Model", data.name, "Model", subClass, { MakeNode( "Version", { FbxProperty::MakeInt32( 232 ) } ), MakeBlock( "Properties70", {}, std::move( properties ) ) } ) );

		// Note: Tools like Blender look for the attribute to tell bones from groups
		if( !bMesh )
		{
			const i64 attributeId = scene.Add( "NodeAttribute", "", "NodeAttribute", bJoint ? "LimbNode" : "Null", { MakeNode( "TypeFlags", { FbxProperty::MakeString( bJoint ? "Skeleton" : "Null" ) } ) } );
			scene.Connect( attributeId, modelIds.back() );
		}
	}

	for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
	{
		const u32 parent = asset.skeleton.bones[bone].parent;
		scene.Connect( modelIds[bone], parent < modelIds.size() ? modelIds[parent] : 0 );
	}
	return modelIds;
}

// Note: The first file a texture is found by makes it, the others share it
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

// Note: FBX materials are Phong ones, roughness, metallic, two-sided and the shader have no place there. A material
// the asset doesn't have, like one in a .mtl library, is written by name with the defaults
i64 WriteMaterial( const ModelAsset& asset, const std::string& name, std::unordered_map<std::string, i64>& textureIds, FbxScene& scene )
{
	MaterialData material;
	material.name = name;
	if( const MaterialData* found = asset.FindMaterial( name ) )
	{
		material = *found;
	}

	// Note: A connected texture replaces the emissive colour, so its strength goes in the factor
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

// Note: Normals and UVs indexed per polygon vertex, so vertices keep sharing them. A vertex without one gets the first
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

// Note: A negative index ends a polygon, the edges list each side once by the vertex it starts from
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
			if( seen.insert( ( static_cast<u64>( std::min( from, to ) ) << 32 ) | std::max( from, to ) ).second )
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

// Note: The first mesh on a bone goes on its model, any other on a model of its own under it. Returns each mesh's geometry
std::vector<i64> WriteMeshes( const ModelAsset& asset, const std::vector<i64>& modelIds, FbxScene& scene )
{
	std::unordered_map<std::string, i64> materialIds;
	std::unordered_map<std::string, i64> textureIds;
	std::vector<bool>                    bCarries( modelIds.size(), false );
	std::vector<i64>                     geometryIds;
	for( const ModelAsset::Mesh& mesh : asset.meshes )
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

		// Note: A polygon's material index counts the model's materials in the order they are connected, polygons
		// without a material get -1, which reads back as the first one when the mesh has others
		std::vector<std::string> slots = mesh.geometry.GetMaterialSlots();
		std::erase( slots, std::string() );
		for( const std::string& slot : slots )
		{
			if( !materialIds.contains( slot ) )
			{
				materialIds[slot] = WriteMaterial( asset, slot, textureIds, scene );
			}
			scene.Connect( materialIds[slot], modelId );
		}
		std::vector<i32> materialIndices;
		for( const Polygon& polygon : slots.empty() ? std::vector<Polygon>() : mesh.geometry.polygons )
		{
			const auto slotIt = std::find( slots.begin(), slots.end(), polygon.materialSlot );
			materialIndices.push_back( slotIt != slots.end() ? static_cast<i32>( slotIt - slots.begin() ) : -1 );
		}

		geometryIds.push_back( scene.Add( "Geometry", "", "Geometry", "Mesh", WriteGeometry( mesh.geometry, materialIndices ) ) );
		scene.Connect( geometryIds.back(), modelId );
	}
	return geometryIds;
}

// Note: A Skin deformer on the geometry, with a Cluster for each bone holding the positions it moves
void WriteSkins( const ModelAsset& asset, const std::vector<i64>& modelIds, const std::vector<i64>& geometryIds, FbxScene& scene )
{
	for( u64 meshIndex = 0; meshIndex < asset.meshes.size(); ++meshIndex )
	{
		const ModelAsset::Mesh& mesh = asset.meshes[meshIndex];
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

			// Note: A bone moving nothing has no lists, as the FBX SDK writes it
			const ModelAsset::SkinBone& bone     = mesh.skin.bones[skinBone];
			std::vector<FbxNode>        children = { MakeNode( "Version", { FbxProperty::MakeInt32( 100 ) } ), MakeNode( "UserData", { FbxProperty::MakeString( "" ), FbxProperty::MakeString( "" ) } ) };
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

void WriteBindPose( const ModelAsset& asset, const std::vector<i64>& modelIds, FbxScene& scene )
{
	std::vector<FbxNode> poseNodes;
	for( u32 bone = 0; bone < asset.GetBoneCount(); ++bone )
	{
		if( asset.bones[bone].bBound )
		{
			poseNodes.push_back( MakeBlock( "PoseNode", {}, { MakeNode( "Node", { FbxProperty::MakeInt64( modelIds[bone] ) } ), MakeArrayNode( "Matrix", MakeMatrixArray( asset.bones[bone].bindMatrix ) ) } ) );
		}
	}
	if( poseNodes.empty() )
		return;

	std::vector<FbxNode> children = { MakeNode( "Type", { FbxProperty::MakeString( "BindPose" ) } ), MakeNode( "Version", { FbxProperty::MakeInt32( 100 ) } ), MakeNode( "NbPoseNodes", { FbxProperty::MakeInt32( static_cast<i32>( poseNodes.size() ) ) } ) };
	children.insert( children.end(), poseNodes.begin(), poseNodes.end() );
	scene.Add( "Pose", "BIND_POSES", "Pose", "BindPose", std::move( children ) );
}

// Note: Sampled once a frame into the order the bone's rotation is written in, as linear keys
AnimationClip::Channel TurnRotation( const AnimationClip::Channel& channel, EulerOrder order, i64 start, i64 stop, double frameRate )
{
	auto turn = [&]( const Vec3& degrees ) { return GetEulerDegrees( MakeEulerRotation( degrees, channel.rotationOrder ), order ); };

	AnimationClip::Channel turned = channel;
	turned.rotationOrder          = order;
	turned.defaultValue           = turn( channel.defaultValue );
	for( std::optional<AnimationClip::Curve>& curve : turned.curves )
	{
		curve = AnimationClip::Curve();
	}

	const i64 ticksPerFrame = std::max<i64>( 1, static_cast<i64>( std::llround( static_cast<double>( AnimationClip::kTicksPerSecond ) / std::max( frameRate, 1.0 ) ) ) );
	Vec3      previous;
	for( i64 time = start;; time = std::min( time + ticksPerFrame, stop ) )
	{
		const Vec3 degrees = time == start ? turn( channel.Sample( time ) ) : UnwrapDegrees( turn( channel.Sample( time ) ), previous );
		previous           = degrees;
		const float axes[3] = { degrees.x, degrees.y, degrees.z };
		for( int axis = 0; axis < 3; ++axis )
		{
			turned.curves[axis]->defaultValue = ( &turned.defaultValue.x )[axis];
			turned.curves[axis]->keys.push_back( AnimationClip::Key{ time, axes[axis], AnimationClip::Key::kLinear } );
		}
		if( time >= stop )
			break;
	}
	return turned;
}

// Note: Key attributes are stored once for each run of keys that share them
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

	std::vector<FbxNode> children = { MakeNode( "Default", { FbxProperty::MakeDouble( curve.defaultValue ) } ), MakeNode( "KeyVer", { FbxProperty::MakeInt32( 4009 ) } ), MakeArrayNode( "KeyTime", MakeInt64Array( std::move( times ) ) ), MakeArrayNode( "KeyValueFloat", MakeFloatArray( std::move( values ) ) ) };
	FbxNode              refCounts = MakeCurveRuns( curve, children );
	children.push_back( std::move( refCounts ) );
	return scene.Add( "AnimationCurve", "", "AnimCurve", "", std::move( children ) );
}

// Note: Each clip a stack of layers, each channel a curve node on its model's Lcl property, named T, R or S as the
// FBX SDK names them, with a curve for each animated axis
void WriteAnimations( const ModelAsset& asset, const std::vector<i64>& modelIds, const std::vector<EulerOrder>& orders, FbxScene& scene )
{
	static const char* kProperties[3] = { "Lcl Translation", "Lcl Rotation", "Lcl Scaling" };
	static const char* kNodeNames[3]  = { "T", "R", "S" };
	static const char* kAxes[3]       = { "d|X", "d|Y", "d|Z" };
	for( const AnimationClip& clip : asset.animationLib.clips )
	{
		auto      time    = []( std::string_view name, i64 value ) { return MakeP( name, "KTime", "Time", "", { FbxProperty::MakeInt64( value ) } ); };
		const i64 stackId = scene.Add( "AnimationStack", clip.name, "AnimStack", "", { MakeBlock( "Properties70", {}, { time( "LocalStart", clip.start ), time( "LocalStop", clip.stop ), time( "ReferenceStart", clip.start ), time( "ReferenceStop", clip.stop ) } ) } );
		for( const AnimationClip::Layer& layer : clip.layers )
		{
			const i64 layerId = scene.Add( "AnimationLayer", layer.name, "AnimLayer", "", {} );
			scene.Connect( layerId, stackId );
			for( const AnimationClip::Channel& source : layer.channels )
			{
				const bool bAnimated = std::any_of( source.curves.begin(), source.curves.end(), []( const std::optional<AnimationClip::Curve>& curve ) { return curve.has_value() && !curve->keys.empty(); } );
				if( source.bone >= modelIds.size() || !bAnimated )
					continue;

				const bool                   bTurn   = source.target == AnimationClip::Target::Rotation && source.rotationOrder != orders[source.bone];
				const AnimationClip::Channel channel = bTurn ? TurnRotation( source, orders[source.bone], clip.start, clip.stop, asset.animationLib.frameRate ) : source;
				const int                    target  = static_cast<int>( channel.target );

				std::vector<FbxNode> defaults;
				for( int axis = 0; axis < 3; ++axis )
				{
					defaults.push_back( MakeP( kAxes[axis], "Number", "", "A", { FbxProperty::MakeDouble( ( &channel.defaultValue.x )[axis] ) } ) );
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

	// Note: The time Blender writes, which the footer code is made from
	const FbxNode timeStamp = MakeBlock( "CreationTimeStamp", {}, { integer( "Version", 1000 ), integer( "Year", 1970 ), integer( "Month", 1 ), integer( "Day", 1 ), integer( "Hour", 10 ), integer( "Minute", 0 ), integer( "Second", 0 ), integer( "Millisecond", 0 ) } );
	return MakeBlock( "FBXHeaderExtension", {}, { integer( "FBXHeaderVersion", 1003 ), integer( "FBXVersion", 7400 ), integer( "EncryptionType", 0 ), timeStamp, MakeNode( "Creator", { FbxProperty::MakeString( "gaia3" ) } ) } );
}

// Note: How many objects of each type there are, in the order they first come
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

FbxNode MakeTakes( const ModelAsset& asset )
{
	std::vector<FbxNode> children = { MakeNode( "Current", { FbxProperty::MakeString( "" ) } ) };
	for( const AnimationClip& clip : asset.animationLib.clips )
	{
		const std::vector<FbxProperty> span = { FbxProperty::MakeInt64( clip.start ), FbxProperty::MakeInt64( clip.stop ) };
		children.push_back( MakeBlock( "Take", { FbxProperty::MakeString( clip.name ) }, { MakeNode( "FileName", { FbxProperty::MakeString( clip.name + ".tak" ) } ), MakeNode( "LocalTime", span ), MakeNode( "ReferenceTime", span ) } ) );
	}
	return MakeBlock( "Takes", {}, std::move( children ) );
}
} // namespace

bool FbxFile::Export( std::string_view path, const ModelAsset& asset )
{
	FbxScene                      scene;
	const std::vector<EulerOrder> orders      = GetRotationOrders( asset );
	const std::vector<i64>        modelIds    = WriteModels( asset, orders, scene );
	const std::vector<i64>        geometryIds = WriteMeshes( asset, modelIds, scene );
	WriteSkins( asset, modelIds, geometryIds, scene );
	WriteBindPose( asset, modelIds, scene );
	WriteAnimations( asset, modelIds, orders, scene );

	FbxProperty fileId;
	fileId.type  = FbxProperty::Type::Raw;
	fileId.bytes = std::string( kFileId.begin(), kFileId.end() );

	const std::string          activeClip = asset.animationLib.clips.empty() ? std::string() : asset.animationLib.clips[0].name;
	const std::vector<FbxNode> document   = { MakeBlock( "Properties70", {}, { MakeP( "SourceObject", "object", "", "", {} ), MakeP( "ActiveAnimStackName", "KString", "", "", { FbxProperty::MakeString( activeClip ) } ) } ), MakeNode( "RootNode", { FbxProperty::MakeInt64( 0 ) } ) };

	FbxDocument file;
	file.version    = 7400;
	file.footerCode = kFooterCode;
	file.nodes      = { MakeHeaderExtension(),
		                MakeNode( "FileId", { fileId } ),
		                MakeNode( "CreationTime", { FbxProperty::MakeString( kCreationTime ) } ),
		                MakeNode( "Creator", { FbxProperty::MakeString( "gaia3" ) } ),
		                MakeGlobalSettings( asset ),
		                MakeBlock( "Documents", {}, { MakeNode( "Count", { FbxProperty::MakeInt32( 1 ) } ), MakeBlock( "Document", { FbxProperty::MakeInt64( scene.nextId++ ), FbxProperty::MakeString( "" ), FbxProperty::MakeString( "Scene" ) }, document ) } ),
		                MakeBlock( "References", {}, {} ),
		                MakeDefinitions( scene.objects ),
		                MakeBlock( "Objects", {}, std::move( scene.objects ) ),
		                MakeBlock( "Connections", {}, std::move( scene.connections ) ),
		                MakeTakes( asset ) };
	return file.Write( path );
}
