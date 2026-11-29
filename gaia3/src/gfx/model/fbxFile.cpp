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

	// Note: Whole numbers, like times in ticks, which a double would round past 2^53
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

// Note: A model's place inside its parent, in the parts FBX keeps it in
TransformParts ReadTransformParts( const PropertyReader& properties )
{
	TransformParts parts;
	parts.translation    = properties.GetVec3( "Lcl Translation", Vec3::V_Zero );
	parts.rotation       = properties.GetVec3( "Lcl Rotation", Vec3::V_Zero );
	parts.scaling        = properties.GetVec3( "Lcl Scaling", Vec3::V_One );
	parts.rotationOrder  = static_cast<int>( properties.GetNumber( "RotationOrder", 0.0 ) );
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
	return MakeTranslation( properties.GetVec3( "GeometricTranslation", Vec3::V_Zero ) ) * TransformParts::MakeEulerRotation( properties.GetVec3( "GeometricRotation", Vec3::V_Zero ), 0 ) *
	       MakeScale( properties.GetVec3( "GeometricScaling", Vec3::V_One ) );
}

// Note: The frames a second of the file's time mode, FBX's numbering, 30 when it names none or one without a fixed rate
double GetFrameRate( const FbxDocument& document )
{
	const FbxNode* settings = document.FindNode( "GlobalSettings" );
	if( settings == nullptr )
		return 30.0;

	const PropertyReader properties( *settings, nullptr );
	static constexpr double kRates[] = { 30.0, 120.0, 100.0, 60.0, 50.0, 48.0, 30.0, 29.97, 29.97, 30.0, 25.0, 24.0, 1000.0, 23.976, 0.0, 96.0, 72.0, 59.94 };
	const int               mode     = static_cast<int>( properties.GetNumber( "TimeMode", 0.0 ) );
	const double            rate     = mode >= 0 && mode < static_cast<int>( std::size( kRates ) ) ? kRates[mode] : 30.0;
	if( rate > 0.0 )
		return rate;

	const double custom = properties.GetNumber( "CustomFrameRate", 30.0 );
	return custom > 0.0 ? custom : 30.0;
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

// Note: A 4x4 matrix as FBX stores it, 16 doubles column after column. Identity when the node has none
Matrix44 ReadMatrix( const FbxNode* node, std::string_view childName )
{
	const std::vector<double>* values = GetDoubles( node, childName );
	Matrix44                   matrix;
	if( values == nullptr || values->size() != 16 )
		return matrix;

	for( int column = 0; column < 4; ++column )
	{
		matrix.col[column] = Vec4( static_cast<float>( ( *values )[column * 4] ), static_cast<float>( ( *values )[column * 4 + 1] ), static_cast<float>( ( *values )[column * 4 + 2] ),
		                           static_cast<float>( ( *values )[column * 4 + 3] ) );
	}
	return matrix;
}

// Note: The objects connected to parent by the connection kind, in the file's order, optionally only those of a class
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

// Note: Skins and their clusters: each cluster is one bone, with the positions it moves and how much, which go into the
// geometry's weights
void ReadSkins( const FbxNode& objectList, const std::unordered_map<i64, const FbxNode*>& objects, const std::vector<Connection>& connections,
                const std::unordered_map<i64, u32>& nodeOfModel, ModelAsset& asset )
{
	for( const FbxNode& object : objectList.children )
	{
		if( object.name != "Deformer" || object.properties.size() < 3 || object.properties[2].bytes != "Skin" )
			continue;

		// Note: The skin deforms the geometry it is connected to, which belongs to one node
		const i64 skinId     = GetObjectId( object );
		u32       geometry   = ModelNode::kNoIndex;
		for( const Connection& connection : connections )
		{
			if( connection.child != skinId || connection.kind != "OO" )
				continue;

			for( const ModelNode& node : asset.nodes )
			{
				if( node.sourceGeometryId == connection.parent && connection.parent != 0 )
				{
					geometry = node.geometry;
				}
			}
		}
		if( geometry >= asset.geometries.size() )
			continue;

		ModelSkin skin;
		skin.geometry = geometry;
		skin.sourceId = skinId;

		PolygonMesh& mesh = asset.geometries[geometry];
		mesh.weights.assign( mesh.positions.size(), {} );
		for( const i64 clusterId : FindChildren( connections, skinId ) )
		{
			const auto clusterIt = objects.find( clusterId );
			if( clusterIt == objects.end() || clusterIt->second->name != "Deformer" )
				continue;

			// Note: The bone is the model connected to the cluster
			SkinBone bone;
			bone.sourceId = clusterId;
			for( const i64 modelId : FindChildren( connections, clusterId ) )
			{
				const auto nodeIt = nodeOfModel.find( modelId );
				if( nodeIt != nodeOfModel.end() )
				{
					bone.node = nodeIt->second;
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
		asset.skins.push_back( std::move( skin ) );
	}
}

// Note: The bind pose's matrix for every node it lists, the first bind pose of the file
void ReadBindPose( const FbxNode& objectList, const std::unordered_map<i64, u32>& nodeOfModel, ModelAsset& asset )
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

			const auto nodeIt = nodeOfModel.find( nodeId->properties[0].integer );
			if( nodeIt != nodeOfModel.end() )
			{
				asset.nodes[nodeIt->second].bindPose = ReadMatrix( &entry, "Matrix" );
			}
		}
		return;
	}
}

// Note: A curve's keys, their attributes stored once for each run of keys that share them
AnimationCurve ReadCurve( const FbxNode& object )
{
	AnimationCurve curve;
	curve.sourceId = GetObjectId( object );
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
		curve.keys.push_back( AnimationKey{ keyTimes[i], keyValues[i] } );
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

// Note: Animation stacks, their layers, and in each layer the curve nodes animating a model's property, each with up
// to three curves, d|X, d|Y and d|Z. Curves on anything but a model are left in the file as they are
void ReadAnimations( const FbxDocument& document, const FbxNode& objectList, const std::unordered_map<i64, const FbxNode*>& objects, const std::vector<Connection>& connections,
                     const std::unordered_map<i64, u32>& nodeOfModel, ModelAsset& asset )
{
	const FbxNode* stackTemplate = FindTemplate( document, "AnimationStack" );
	for( const FbxNode& object : objectList.children )
	{
		if( object.name != "AnimationStack" )
			continue;

		const PropertyReader properties( object, stackTemplate );
		AnimationClip        clip;
		clip.name     = GetObjectName( object );
		clip.sourceId = GetObjectId( object );
		clip.start    = properties.GetInteger( "LocalStart", 0 );
		clip.stop     = properties.GetInteger( "LocalStop", 0 );

		for( const i64 layerId : FindChildren( connections, clip.sourceId ) )
		{
			const auto layerIt = objects.find( layerId );
			if( layerIt == objects.end() || layerIt->second->name != "AnimationLayer" )
				continue;

			AnimationLayer layer;
			layer.name     = GetObjectName( *layerIt->second );
			layer.sourceId = layerId;
			for( const i64 curveNodeId : FindChildren( connections, layerId ) )
			{
				const auto curveNodeIt = objects.find( curveNodeId );
				if( curveNodeIt == objects.end() || curveNodeIt->second->name != "AnimationCurveNode" )
					continue;

				AnimationChannel channel;
				channel.sourceId = curveNodeId;
				for( const Connection& connection : connections )
				{
					if( connection.child == curveNodeId && connection.kind == "OP" && nodeOfModel.contains( connection.parent ) )
					{
						channel.node     = nodeOfModel.at( connection.parent );
						channel.property = connection.property;
					}
				}
				if( channel.node == ModelNode::kNoIndex )
					continue;

				const PropertyReader curveNodeProperties( *curveNodeIt->second, nullptr );
				channel.defaultValue = Vec3( static_cast<float>( curveNodeProperties.GetNumber( "d|X", 0.0 ) ), static_cast<float>( curveNodeProperties.GetNumber( "d|Y", 0.0 ) ),
				                             static_cast<float>( curveNodeProperties.GetNumber( "d|Z", 0.0 ) ) );
				for( const Connection& connection : connections )
				{
					const auto curveIt = objects.find( connection.child );
					if( connection.parent != curveNodeId || connection.kind != "OP" || curveIt == objects.end() || curveIt->second->name != "AnimationCurve" )
						continue;

					const int part = connection.property == "d|X" ? 0 : ( connection.property == "d|Y" ? 1 : ( connection.property == "d|Z" ? 2 : -1 ) );
					if( part >= 0 )
					{
						channel.curves[part] = ReadCurve( *curveIt->second );
					}
				}
				layer.channels.push_back( std::move( channel ) );
			}
			clip.layers.push_back( std::move( layer ) );
		}
		asset.clips.push_back( std::move( clip ) );
	}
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
	asset.frameRate   = GetFrameRate( *document );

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
		node.type              = object.properties.size() > 2 ? object.properties[2].bytes : "";
		node.transformParts    = ReadTransformParts( properties );
		node.transform         = Transform::FromMatrix44( node.transformParts->ToMatrix44() );
		node.geometryTransform = Transform::FromMatrix44( GetGeometricMatrix( properties ) );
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

	ReadSkins( *objectList, objects, connections, nodeOfModel, asset );
	ReadBindPose( *objectList, nodeOfModel, asset );
	ReadAnimations( *document, *objectList, objects, connections, nodeOfModel, asset );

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
// Note: Doubles count as the same when they read as the same float, as the asset keeps floats, so values read from a
// file in doubles and left alone don't count as changed
bool HaveSameValues( const FbxProperty& a, const FbxProperty& b )
{
	if( a.type != b.type || a.floats != b.floats || a.int64s != b.int64s || a.int32s != b.int32s || a.bools != b.bools || a.doubles.size() != b.doubles.size() )
		return false;

	for( u64 i = 0; i < a.doubles.size(); ++i )
	{
		if( static_cast<float>( a.doubles[i] ) != static_cast<float>( b.doubles[i] ) )
			return false;
	}
	return true;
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

// Note: A connection to one property of the parent, like a curve node to a model's "Lcl Rotation"
FbxNode MakePropertyConnection( i64 child, i64 parent, std::string_view property )
{
	FbxNode connection = MakeConnection( "OP", child, parent );
	connection.properties.push_back( FbxProperty::MakeString( property ) );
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
			bSame = static_cast<float>( GetNumber( entry.properties[4 + i] ) ) == static_cast<float>( values[i] );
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

// Note: The node's translation, rotation and scaling, only those that differ from what the model holds, so unchanged
// ones keep their exact doubles and the ones left to the defaults aren't added. The other parts aren't edited
void WriteTransformParts( const ModelNode& node, FbxNode& model, const FbxNode* modelTemplate )
{
	TransformParts parts;
	if( node.transformParts.has_value() )
	{
		parts = *node.transformParts;
	}
	else
	{
		parts.SetFromTransform( node.transform );
	}

	const TransformParts file = ReadTransformParts( PropertyReader( model, modelTemplate ) );
	const struct
	{
		const char* name;
		Vec3        value;
		Vec3        fileValue;
	} values[] = { { "Lcl Translation", parts.translation, file.translation }, { "Lcl Rotation", parts.rotation, file.rotation }, { "Lcl Scaling", parts.scaling, file.scaling } };
	for( const auto& value : values )
	{
		if( !( value.value == value.fileValue ) )
		{
			SetPropertyValues( model, value.name, value.name, { value.value.x, value.value.y, value.value.z } );
		}
	}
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
FbxProperty MakeMatrixProperty( const Matrix44& matrix )
{
	FbxProperty values = MakeArrayProperty( FbxProperty::Type::DoubleArray );
	for( int column = 0; column < 4; ++column )
	{
		values.doubles.insert( values.doubles.end(), { matrix.col[column].x, matrix.col[column].y, matrix.col[column].z, matrix.col[column].w } );
	}
	return values;
}

FbxNode* FindObjectById( FbxNode& objects, i64 id )
{
	for( FbxNode& object : objects.children )
	{
		if( GetObjectId( object ) == id )
			return &object;
	}
	return nullptr;
}

// Note: The ids of a skin's clusters in the file, by their connections to it
std::vector<i64> FindClusters( const FbxNode& links, i64 skinId )
{
	std::vector<i64> clusters;
	for( const FbxNode& link : links.children )
	{
		if( link.properties.size() >= 3 && link.properties[0].bytes == "OO" && link.properties[2].integer == skinId )
		{
			clusters.push_back( link.properties[1].integer );
		}
	}
	return clusters;
}

// Note: Writes each skin into its file skin and clusters: the positions each bone moves and how much, in position order,
// and the bind matrices. Skins and bones made since get new objects, clusters of bones the skin lost go
void WriteSkins( const ModelAsset& asset, const std::vector<i64>& nodeIds, const std::vector<i64>& geometryIds, FbxNode& objects, FbxNode& links, i64& nextId,
                 std::vector<FbxNode>& newObjects, std::vector<FbxNode>& newLinks )
{
	std::unordered_set<i64> lostClusters;
	for( const ModelSkin& skin : asset.skins )
	{
		if( skin.geometry >= asset.geometries.size() || geometryIds[skin.geometry] == 0 )
			continue;

		const PolygonMesh& mesh   = asset.geometries[skin.geometry];
		i64                skinId = skin.sourceId;
		if( skinId == 0 || FindObjectById( objects, skinId ) == nullptr )
		{
			skinId = nextId++;
			FbxNode skinObject;
			skinObject.name       = "Deformer";
			skinObject.properties = { FbxProperty::MakeInt64( skinId ), FbxProperty::MakeString( kNameSeparator + "Deformer" ), FbxProperty::MakeString( "Skin" ) };
			FbxNode version;
			version.name       = "Version";
			version.properties = { FbxProperty::MakeInt32( 101 ) };
			FbxNode accuracy;
			accuracy.name       = "Link_DeformAcuracy";
			accuracy.properties = { FbxProperty::MakeDouble( 50.0 ) };
			skinObject.children = { version, accuracy };
			newObjects.push_back( skinObject );
			newLinks.push_back( MakeConnection( "OO", skinId, geometryIds[skin.geometry] ) );
		}

		std::unordered_set<i64> keptClusters;
		for( u32 boneIndex = 0; boneIndex < skin.bones.size(); ++boneIndex )
		{
			const SkinBone& bone    = skin.bones[boneIndex];
			FbxProperty     indices = MakeArrayProperty( FbxProperty::Type::Int32Array );
			FbxProperty     weights = MakeArrayProperty( FbxProperty::Type::DoubleArray );
			for( u32 position = 0; position < mesh.weights.size(); ++position )
			{
				for( const VertexWeight& weight : mesh.weights[position] )
				{
					if( weight.bone == boneIndex )
					{
						indices.int32s.push_back( static_cast<i32>( position ) );
						weights.doubles.push_back( weight.weight );
					}
				}
			}

			FbxNode* cluster = bone.sourceId != 0 ? FindObjectById( objects, bone.sourceId ) : nullptr;
			FbxNode  newCluster;
			if( cluster == nullptr )
			{
				const i64 clusterId   = nextId++;
				newCluster.name       = "Deformer";
				newCluster.properties = { FbxProperty::MakeInt64( clusterId ), FbxProperty::MakeString( kNameSeparator + "SubDeformer" ), FbxProperty::MakeString( "Cluster" ) };
				FbxNode version;
				version.name       = "Version";
				version.properties = { FbxProperty::MakeInt32( 100 ) };
				newCluster.children.push_back( version );
				cluster = &newCluster;
				newLinks.push_back( MakeConnection( "OO", clusterId, skinId ) );
				if( bone.node < nodeIds.size() )
				{
					newLinks.push_back( MakeConnection( "OO", nodeIds[bone.node], clusterId ) );
				}
			}
			keptClusters.insert( GetObjectId( *cluster ) );

			// Note: A bone moving nothing has no lists, as the FBX SDK writes it
			if( !indices.int32s.empty() || cluster->FindChild( "Indexes" ) != nullptr )
			{
				SetArrayChild( *cluster, "Indexes", indices );
				SetArrayChild( *cluster, "Weights", weights );
			}
			SetArrayChild( *cluster, "Transform", MakeMatrixProperty( bone.meshBindMatrix ) );
			SetArrayChild( *cluster, "TransformLink", MakeMatrixProperty( bone.boneBindMatrix ) );
			if( cluster == &newCluster )
			{
				newObjects.push_back( newCluster );
			}
		}

		for( const i64 clusterId : FindClusters( links, skinId ) )
		{
			if( !keptClusters.contains( clusterId ) )
			{
				lostClusters.insert( clusterId );
			}
		}
	}

	std::erase_if( links.children, [&lostClusters]( const FbxNode& link ) {
		return link.properties.size() >= 3 && ( lostClusters.contains( link.properties[1].integer ) || lostClusters.contains( link.properties[2].integer ) );
	} );
	std::erase_if( objects.children, [&lostClusters]( const FbxNode& object ) { return lostClusters.contains( GetObjectId( object ) ); } );
}

// Note: Each node's bind pose into the first bind pose's entry for it. Nodes the pose doesn't list stay out of it,
// unless they are new, like a bone just added, then they are added to it. A file without a bind pose gets none
void WriteBindPose( const ModelAsset& asset, const std::vector<i64>& nodeIds, FbxNode& objects )
{
	for( FbxNode& object : objects.children )
	{
		if( object.name != "Pose" || object.properties.size() < 3 || object.properties[2].bytes != "BindPose" )
			continue;

		for( FbxNode& entry : object.children )
		{
			const FbxNode* nodeId = entry.FindChild( "Node" );
			if( entry.name != "PoseNode" || nodeId == nullptr || nodeId->properties.empty() )
				continue;

			for( const ModelNode& node : asset.nodes )
			{
				if( node.sourceId == nodeId->properties[0].integer && node.bindPose.has_value() )
				{
					SetArrayChild( entry, "Matrix", MakeMatrixProperty( *node.bindPose ) );
				}
			}
		}

		for( u64 i = 0; i < asset.nodes.size(); ++i )
		{
			const ModelNode& node = asset.nodes[i];
			if( !node.bindPose.has_value() || node.sourceId == nodeIds[i] )
				continue;

			FbxNode poseNode;
			poseNode.name = "PoseNode";
			FbxNode idNode;
			idNode.name       = "Node";
			idNode.properties = { FbxProperty::MakeInt64( nodeIds[i] ) };
			FbxNode matrix;
			matrix.name       = "Matrix";
			matrix.properties = { MakeMatrixProperty( *node.bindPose ) };
			poseNode.children = { idNode, matrix };
			object.children.push_back( poseNode );
		}

		// Note: The count says how many entries follow
		if( FbxNode* count = object.FindChild( "NbPoseNodes" ); count != nullptr && !count->properties.empty() )
		{
			const i64 entries = std::count_if( object.children.begin(), object.children.end(), []( const FbxNode& child ) { return child.name == "PoseNode"; } );
			if( count->properties[0].integer != entries )
			{
				count->properties[0].integer = entries;
			}
		}
		return;
	}
}

// Note: A whole number value of a Properties70, like a time in ticks
void SetIntegerProperty( FbxNode& object, std::string_view name, std::string_view type, std::string_view label, i64 value )
{
	FbxNode& list = FindOrAddChild( object, "Properties70" );
	for( FbxNode& entry : list.children )
	{
		if( entry.properties.empty() || entry.properties[0].bytes != name )
			continue;

		if( entry.properties.size() == 5 && entry.properties[4].integer == value )
			return;

		entry.properties.resize( 4 );
		entry.properties.push_back( FbxProperty::MakeInt64( value ) );
		return;
	}

	FbxNode entry;
	entry.name       = "P";
	entry.properties = { FbxProperty::MakeString( name ), FbxProperty::MakeString( type ), FbxProperty::MakeString( label ), FbxProperty::MakeString( "" ), FbxProperty::MakeInt64( value ) };
	list.children.push_back( entry );
}

// Note: A curve's keys into its object, the key attributes stored once for each run of keys that share them, as the
// FBX SDK writes them. Attributes that didn't change keep the file's own runs
void WriteCurve( FbxNode& object, const AnimationCurve& curve )
{
	if( FbxNode* defaultValue = object.FindChild( "Default" ); defaultValue != nullptr && !defaultValue->properties.empty() &&
	                                                       static_cast<float>( GetNumber( defaultValue->properties[0] ) ) != curve.defaultValue )
	{
		defaultValue->properties[0] = FbxProperty::MakeDouble( curve.defaultValue );
	}

	FbxProperty times  = MakeArrayProperty( FbxProperty::Type::Int64Array );
	FbxProperty values = MakeArrayProperty( FbxProperty::Type::FloatArray );
	for( const AnimationKey& key : curve.keys )
	{
		times.int64s.push_back( key.time );
		values.floats.push_back( key.value );
	}
	SetArrayChild( object, "KeyTime", times );
	SetArrayChild( object, "KeyValueFloat", values );

	const AnimationCurve current = ReadCurve( object );
	bool                 bSame   = current.keys.size() == curve.keys.size();
	for( u64 i = 0; bSame && i < curve.keys.size(); ++i )
	{
		bSame = current.keys[i].flags == curve.keys[i].flags && current.keys[i].data == curve.keys[i].data;
	}
	if( bSame )
		return;

	FbxProperty flags     = MakeArrayProperty( FbxProperty::Type::Int32Array );
	FbxProperty data      = MakeArrayProperty( FbxProperty::Type::FloatArray );
	FbxProperty refCounts = MakeArrayProperty( FbxProperty::Type::Int32Array );
	for( u64 i = 0; i < curve.keys.size(); ++i )
	{
		const AnimationKey& key = curve.keys[i];
		if( i > 0 && key.flags == curve.keys[i - 1].flags && key.data == curve.keys[i - 1].data )
		{
			++refCounts.int32s.back();
			continue;
		}
		flags.int32s.push_back( key.flags );
		data.floats.insert( data.floats.end(), key.data.begin(), key.data.end() );
		refCounts.int32s.push_back( 1 );
	}
	SetArrayChild( object, "KeyAttrFlags", flags );
	SetArrayChild( object, "KeyAttrDataFloat", data );
	SetArrayChild( object, "KeyAttrRefCount", refCounts );
}

// Note: A new curve object, as the FBX SDK writes one, with its keys
FbxNode MakeCurveObject( i64 id, const AnimationCurve& curve )
{
	FbxNode object;
	object.name       = "AnimationCurve";
	object.properties = { FbxProperty::MakeInt64( id ), FbxProperty::MakeString( kNameSeparator + "AnimCurve" ), FbxProperty::MakeString( "" ) };
	FbxNode defaultValue;
	defaultValue.name       = "Default";
	defaultValue.properties = { FbxProperty::MakeDouble( curve.defaultValue ) };
	FbxNode version;
	version.name       = "KeyVer";
	version.properties = { FbxProperty::MakeInt32( 4009 ) };
	object.children    = { defaultValue, version };
	WriteCurve( object, curve );

	// Note: Keys without flags or data still get their lists, WriteCurve leaves out ones that match what is there
	if( object.FindChild( "KeyAttrFlags" ) == nullptr )
	{
		FbxProperty flags     = MakeArrayProperty( FbxProperty::Type::Int32Array );
		FbxProperty data      = MakeArrayProperty( FbxProperty::Type::FloatArray );
		FbxProperty refCounts = MakeArrayProperty( FbxProperty::Type::Int32Array );
		flags.int32s          = { 0 };
		data.floats           = { 0.0f, 0.0f, 0.0f, 0.0f };
		refCounts.int32s      = { static_cast<i32>( curve.keys.size() ) };
		SetArrayChild( object, "KeyAttrFlags", flags );
		SetArrayChild( object, "KeyAttrDataFloat", data );
		SetArrayChild( object, "KeyAttrRefCount", refCounts );
	}
	return object;
}

// Note: A new curve node of a channel, named T, R or S for the property it animates like the FBX SDK names them
FbxNode MakeCurveNodeObject( i64 id, const AnimationChannel& channel )
{
	const std::string name = channel.property == "Lcl Translation" ? "T" : ( channel.property == "Lcl Rotation" ? "R" : ( channel.property == "Lcl Scaling" ? "S" : channel.property ) );
	FbxNode           object;
	object.name       = "AnimationCurveNode";
	object.properties = { FbxProperty::MakeInt64( id ), FbxProperty::MakeString( name + kNameSeparator + "AnimCurveNode" ), FbxProperty::MakeString( "" ) };
	SetPropertyValues( object, "d|X", "Number", { channel.defaultValue.x } );
	SetPropertyValues( object, "d|Y", "Number", { channel.defaultValue.y } );
	SetPropertyValues( object, "d|Z", "Number", { channel.defaultValue.z } );
	return object;
}

// Note: Clips' ranges, channels' values where they have no curve, and every curve's keys, into their file objects.
// Channels and curves the file doesn't have, like ones auto key made, are added to their layer. New clips and layers
// can't be written yet, nothing makes them
void WriteAnimations( const ModelAsset& asset, const std::vector<i64>& nodeIds, FbxNode& objects, i64& nextId, std::vector<FbxNode>& newObjects, std::vector<FbxNode>& newLinks )
{
	bool bWarned = false;
	auto warnNew = [&bWarned]( std::string_view what ) {
		if( !bWarned )
		{
			GAIA_WARN( "FbxFile: a new {} isn't written, only ones read from the file are", what );
			bWarned = true;
		}
	};

	for( const AnimationClip& clip : asset.clips )
	{
		FbxNode* stack = clip.sourceId != 0 ? FindObjectById( objects, clip.sourceId ) : nullptr;
		if( stack == nullptr )
		{
			warnNew( "animation" );
			continue;
		}

		const PropertyReader current( *stack, nullptr );
		if( current.GetInteger( "LocalStart", 0 ) != clip.start )
		{
			SetIntegerProperty( *stack, "LocalStart", "KTime", "Time", clip.start );
		}
		if( current.GetInteger( "LocalStop", 0 ) != clip.stop )
		{
			SetIntegerProperty( *stack, "LocalStop", "KTime", "Time", clip.stop );
		}

		for( const AnimationLayer& layer : clip.layers )
		{
			const bool bLayerInFile = layer.sourceId != 0 && FindObjectById( objects, layer.sourceId ) != nullptr;
			for( const AnimationChannel& channel : layer.channels )
			{
				FbxNode* curveNode   = channel.sourceId != 0 ? FindObjectById( objects, channel.sourceId ) : nullptr;
				i64      curveNodeId = channel.sourceId;
				if( curveNode == nullptr )
				{
					if( !bLayerInFile || channel.node >= nodeIds.size() )
					{
						warnNew( "animation layer" );
						continue;
					}

					curveNodeId = nextId++;
					newObjects.push_back( MakeCurveNodeObject( curveNodeId, channel ) );
					newLinks.push_back( MakeConnection( "OO", curveNodeId, layer.sourceId ) );
					newLinks.push_back( MakePropertyConnection( curveNodeId, nodeIds[channel.node], channel.property ) );
				}
				else
				{
					SetPropertyValues( *curveNode, "d|X", "Number", { channel.defaultValue.x } );
					SetPropertyValues( *curveNode, "d|Y", "Number", { channel.defaultValue.y } );
					SetPropertyValues( *curveNode, "d|Z", "Number", { channel.defaultValue.z } );
				}

				static const char* kParts[3] = { "d|X", "d|Y", "d|Z" };
				for( int part = 0; part < 3; ++part )
				{
					const std::optional<AnimationCurve>& curve = channel.curves[part];
					if( !curve.has_value() )
						continue;

					FbxNode* curveObject = curve->sourceId != 0 ? FindObjectById( objects, curve->sourceId ) : nullptr;
					if( curveObject == nullptr )
					{
						const i64 curveId = nextId++;
						newObjects.push_back( MakeCurveObject( curveId, *curve ) );
						newLinks.push_back( MakePropertyConnection( curveId, curveNodeId, kParts[part] ) );
						continue;
					}
					WriteCurve( *curveObject, *curve );
				}
			}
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

	FbxDocument    document      = *asset.sourceDocument;
	const FbxNode* modelTemplate = FindTemplate( *asset.sourceDocument, "Model" );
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

	// Note: What only served a removed object goes with it: a removed geometry's skin and its clusters, and a removed
	// model's attributes and the curves animating it
	std::unordered_map<i64, std::string> kindOf;
	for( const FbxNode& object : objects->children )
	{
		kindOf[GetObjectId( object )] = object.name;
	}
	for( int pass = 0; pass < 3; ++pass )
	{
		for( const FbxNode& link : links->children )
		{
			if( link.properties.size() < 3 || !removed.contains( link.properties[2].integer ) )
				continue;

			const std::string& kind = kindOf[link.properties[1].integer];
			if( kind == "Deformer" || kind == "NodeAttribute" || kind == "AnimationCurveNode" || kind == "AnimationCurve" )
			{
				removed.insert( link.properties[1].integer );
			}
		}
	}

	// Note: Removed models' child models move up to their parent, the bind pose stops listing them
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
		if( link.properties.size() >= 3 && link.properties[0].bytes == "OO" && !removed.contains( link.properties[1].integer ) && kindOf[link.properties[1].integer] == "Model" )
		{
			i64& parent = link.properties[2].integer;
			while( removed.contains( parent ) && parentOf.contains( parent ) )
			{
				parent = parentOf[parent];
			}
		}
	}
	for( FbxNode& object : objects->children )
	{
		if( object.name != "Pose" )
			continue;

		const u64 before = object.children.size();
		std::erase_if( object.children, [&removed]( const FbxNode& entry ) {
			const FbxNode* nodeId = entry.FindChild( "Node" );
			return entry.name == "PoseNode" && nodeId != nullptr && !nodeId->properties.empty() && removed.contains( nodeId->properties[0].integer );
		} );
		FbxNode* count = object.FindChild( "NbPoseNodes" );
		if( object.children.size() != before && count != nullptr && !count->properties.empty() )
		{
			count->properties[0].integer -= static_cast<i64>( before - object.children.size() );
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
	std::vector<i64>     geometryIds( asset.geometries.size(), 0 );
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
			const char* modelType = node.geometry < asset.geometries.size() ? "Mesh" : ( node.IsBone() ? "LimbNode" : "Null" );
			model.properties      = { FbxProperty::MakeInt64( modelId ), FbxProperty::MakeString( objectName ), FbxProperty::MakeString( modelType ) };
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

			// Note: A bone also has a skeleton attribute, which is what tools like Blender look for
			if( node.IsBone() )
			{
				const i64 attributeId = nextId++;
				FbxNode   attribute;
				attribute.name       = "NodeAttribute";
				attribute.properties = { FbxProperty::MakeInt64( attributeId ), FbxProperty::MakeString( node.name + kNameSeparator + "NodeAttribute" ), FbxProperty::MakeString( "LimbNode" ) };
				FbxNode typeFlags;
				typeFlags.name       = "TypeFlags";
				typeFlags.properties = { FbxProperty::MakeString( "Skeleton" ) };
				attribute.children   = { typeFlags };
				newObjects.push_back( attribute );
				newLinks.push_back( MakeConnection( "OO", attributeId, modelId ) );
			}
		}
		else
		{
			FbxNode& model = *objectById[modelId];
			if( model.properties.size() > 1 && model.properties[1].bytes != objectName )
			{
				model.properties[1].bytes = objectName;
			}
			WriteTransformParts( node, model, modelTemplate );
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
			geometryIds[node.geometry] = nextId;
			++nextId;
		}
		else
		{
			geometryIds[node.geometry] = node.sourceGeometryId;
			FbxNode& geometry = *objectById[node.sourceGeometryId];
			WriteGeometry( geometry, mesh, materialIndices );
			CompleteLayers( geometry );
		}
	}

	WriteMaterials( asset, *objects, *links, nextId, newObjects, newLinks );
	WriteSkins( asset, nodeIds, geometryIds, *objects, *links, nextId, newObjects, newLinks );
	WriteBindPose( asset, nodeIds, *objects );
	WriteAnimations( asset, nodeIds, *objects, nextId, newObjects, newLinks );
	objects->children.insert( objects->children.end(), newObjects.begin(), newObjects.end() );
	links->children.insert( links->children.end(), newLinks.begin(), newLinks.end() );
	UpdateDefinitionCounts( document );
	return document.Write( path );
}