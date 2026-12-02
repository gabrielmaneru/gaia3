#include "testHelpers.h"
#include "testSkinning.h"

#include <gfx/model/utils/fbxDocument.h>
#include <gfx/model/utils/fbxFile.h>
#include <gfx/model/skeleton.h>
#include <math/mathHelpers.h>
#include <math/quaternionTransforms.h>

#include <algorithm>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace
{
std::string MakeName( const std::string& name, const std::string& kind )
{
	return name + std::string( "\x00\x01", 2 ) + kind;
}

FbxNode MakeNode( const std::string& name, std::vector<FbxProperty> properties = {}, std::vector<FbxNode> children = {} )
{
	FbxNode node;
	node.name       = name;
	node.properties = std::move( properties );
	node.children   = std::move( children );
	return node;
}

FbxNode MakeP( const std::string& name, const std::string& type, std::vector<FbxProperty> values )
{
	std::vector<FbxProperty> properties = { FbxProperty::MakeString( name ), FbxProperty::MakeString( type ), FbxProperty::MakeString( "" ), FbxProperty::MakeString( "" ) };
	properties.insert( properties.end(), values.begin(), values.end() );
	return MakeNode( "P", properties );
}

FbxNode MakeVectorP( const std::string& name, double x, double y, double z )
{
	return MakeP( name, "Vector3D", { FbxProperty::MakeDouble( x ), FbxProperty::MakeDouble( y ), FbxProperty::MakeDouble( z ) } );
}

FbxProperty MakeDoubles( std::vector<double> values )
{
	FbxProperty property;
	property.type    = FbxProperty::Type::DoubleArray;
	property.doubles = std::move( values );
	return property;
}

FbxProperty MakeInts( std::vector<i32> values )
{
	FbxProperty property;
	property.type   = FbxProperty::Type::Int32Array;
	property.int32s = std::move( values );
	return property;
}

FbxNode MakeLink( const std::string& kind, i64 child, i64 parent, const std::string& property = "" )
{
	FbxNode link = MakeNode( "C", { FbxProperty::MakeString( kind ), FbxProperty::MakeInt64( child ), FbxProperty::MakeInt64( parent ) } );
	if( !property.empty() )
	{
		link.properties.push_back( FbxProperty::MakeString( property ) );
	}
	return link;
}

// Note: Pre-rotated square under a group turned a quarter around Y, bConnectWood leaves wood out of its materials
FbxDocument MakeSmallFbx( bool bConnectWood = true )
{
	FbxDocument document;
	document.nodes.push_back( MakeNode( "GlobalSettings", {}, { MakeNode( "Properties70", {}, { MakeP( "UpAxis", "int", { FbxProperty::MakeInt32( 1 ) } ), MakeP( "UnitScaleFactor", "double", { FbxProperty::MakeDouble( 100.0 ) } ) } ) } ) );

	FbxNode modelType = MakeNode( "ObjectType", { FbxProperty::MakeString( "Model" ) }, { MakeNode( "Count", { FbxProperty::MakeInt32( 2 ) } ), MakeNode( "PropertyTemplate", { FbxProperty::MakeString( "FbxNode" ) }, { MakeNode( "Properties70", {}, { MakeVectorP( "Lcl Scaling", 1, 1, 1 ) } ) } ) } );
	document.nodes.push_back( MakeNode( "Definitions", {}, { MakeNode( "Count", { FbxProperty::MakeInt32( 6 ) } ), modelType, MakeNode( "ObjectType", { FbxProperty::MakeString( "Geometry" ) }, { MakeNode( "Count", { FbxProperty::MakeInt32( 1 ) } ) } ), MakeNode( "ObjectType", { FbxProperty::MakeString( "Material" ) }, { MakeNode( "Count", { FbxProperty::MakeInt32( 2 ) } ) } ), MakeNode( "ObjectType", { FbxProperty::MakeString( "Texture" ) }, { MakeNode( "Count", { FbxProperty::MakeInt32( 1 ) } ) } ) } ) );

	FbxNode square = MakeNode( "Model", { FbxProperty::MakeInt64( 10 ), FbxProperty::MakeString( MakeName( "Square", "Model" ) ), FbxProperty::MakeString( "Mesh" ) }, { MakeNode( "Properties70", {}, { MakeVectorP( "Lcl Translation", 1, 0, 0 ), MakeVectorP( "PreRotation", -90, 0, 0 ) } ) } );
	FbxNode group  = MakeNode( "Model", { FbxProperty::MakeInt64( 11 ), FbxProperty::MakeString( MakeName( "Group", "Model" ) ), FbxProperty::MakeString( "Null" ) }, { MakeNode( "Properties70", {}, { MakeVectorP( "Lcl Rotation", 0, 90, 0 ) } ) } );

	FbxNode normals   = MakeNode( "LayerElementNormal", { FbxProperty::MakeInt32( 0 ) }, { MakeNode( "MappingInformationType", { FbxProperty::MakeString( "ByPolygonVertex" ) } ), MakeNode( "ReferenceInformationType", { FbxProperty::MakeString( "Direct" ) } ), MakeNode( "Normals", { MakeDoubles( { 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1 } ) } ) } );
	FbxNode uvs       = MakeNode( "LayerElementUV", { FbxProperty::MakeInt32( 0 ) }, { MakeNode( "MappingInformationType", { FbxProperty::MakeString( "ByPolygonVertex" ) } ), MakeNode( "ReferenceInformationType", { FbxProperty::MakeString( "IndexToDirect" ) } ), MakeNode( "UV", { MakeDoubles( { 0, 0, 1, 0, 1, 1, 0, 1 } ) } ), MakeNode( "UVIndex", { MakeInts( { 0, 1, 2, 0, 2, 3 } ) } ) } );
	FbxNode materials = MakeNode( "LayerElementMaterial", { FbxProperty::MakeInt32( 0 ) }, { MakeNode( "MappingInformationType", { FbxProperty::MakeString( "ByPolygon" ) } ), MakeNode( "ReferenceInformationType", { FbxProperty::MakeString( "IndexToDirect" ) } ), MakeNode( "Materials", { MakeInts( { 0, bConnectWood ? 1 : 0 } ) } ) } );
	FbxNode geometry  = MakeNode( "Geometry", { FbxProperty::MakeInt64( 20 ), FbxProperty::MakeString( MakeName( "", "Geometry" ) ), FbxProperty::MakeString( "Mesh" ) }, { MakeNode( "Vertices", { MakeDoubles( { 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0 } ) } ), MakeNode( "PolygonVertexIndex", { MakeInts( { 0, 1, ~2, 0, 2, ~3 } ) } ), MakeNode( "Edges", { MakeInts( { 0, 1, 2, 5 } ) } ), normals, uvs, materials } );

	FbxNode stone   = MakeNode( "Material", { FbxProperty::MakeInt64( 30 ), FbxProperty::MakeString( MakeName( "Stone", "Material" ) ), FbxProperty::MakeString( "" ) } );
	FbxNode wood    = MakeNode( "Material", { FbxProperty::MakeInt64( 31 ), FbxProperty::MakeString( MakeName( "Wood", "Material" ) ), FbxProperty::MakeString( "" ) }, { MakeNode( "Properties70", {}, { MakeP( "DiffuseColor", "Color", { FbxProperty::MakeDouble( 0.5 ), FbxProperty::MakeDouble( 0.25 ), FbxProperty::MakeDouble( 0.0 ) } ) } ) } );
	FbxNode texture = MakeNode( "Texture", { FbxProperty::MakeInt64( 40 ), FbxProperty::MakeString( MakeName( "bricks", "Texture" ) ), FbxProperty::MakeString( "" ) }, { MakeNode( "RelativeFilename", { FbxProperty::MakeString( "C:\\art\\bricks.png" ) } ) } );
	document.nodes.push_back( MakeNode( "Objects", {}, { square, group, geometry, stone, wood, texture } ) );

	std::vector<FbxNode> links = { MakeLink( "OO", 10, 11 ), MakeLink( "OO", 11, 0 ), MakeLink( "OO", 20, 10 ), MakeLink( "OO", 30, 10 ), MakeLink( "OP", 40, 30, "DiffuseColor" ) };
	if( bConnectWood )
	{
		links.push_back( MakeLink( "OO", 31, 10 ) );
	}
	document.nodes.push_back( MakeNode( "Connections", {}, links ) );
	return document;
}

FbxProperty MakeInt64s( std::vector<i64> values )
{
	FbxProperty property;
	property.type   = FbxProperty::Type::Int64Array;
	property.int64s = std::move( values );
	return property;
}

FbxProperty MakeFloats( std::vector<float> values )
{
	FbxProperty property;
	property.type   = FbxProperty::Type::FloatArray;
	property.floats = std::move( values );
	return property;
}

std::vector<double> MakeTranslationValues( double x, double y, double z )
{
	return { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1 };
}

FbxDocument MakeSkinnedFbx()
{
	FbxDocument document = MakeSmallFbx();
	FbxNode&    objects  = *document.FindNode( "Objects" );
	FbxNode&    links    = *document.FindNode( "Connections" );

	objects.children.push_back( MakeNode( "Model", { FbxProperty::MakeInt64( 12 ), FbxProperty::MakeString( MakeName( "Bone", "Model" ) ), FbxProperty::MakeString( "LimbNode" ) } ) );
	objects.children.push_back( MakeNode( "Deformer", { FbxProperty::MakeInt64( 50 ), FbxProperty::MakeString( MakeName( "", "Deformer" ) ), FbxProperty::MakeString( "Skin" ) } ) );
	objects.children.push_back( MakeNode( "Deformer", { FbxProperty::MakeInt64( 51 ), FbxProperty::MakeString( MakeName( "", "SubDeformer" ) ), FbxProperty::MakeString( "Cluster" ) }, { MakeNode( "Indexes", { MakeInts( { 0, 1, 2, 3 } ) } ), MakeNode( "Weights", { MakeDoubles( { 1, 1, 0.5, 0.25 } ) } ), MakeNode( "Transform", { MakeDoubles( MakeTranslationValues( 0, 0, 0 ) ) } ), MakeNode( "TransformLink", { MakeDoubles( MakeTranslationValues( 0, 3, 0 ) ) } ) } ) );
	objects.children.push_back( MakeNode( "Pose", { FbxProperty::MakeInt64( 60 ), FbxProperty::MakeString( MakeName( "BIND_POSES", "Pose" ) ), FbxProperty::MakeString( "BindPose" ) }, { MakeNode( "NbPoseNodes", { FbxProperty::MakeInt32( 1 ) } ), MakeNode( "PoseNode", {}, { MakeNode( "Node", { FbxProperty::MakeInt64( 12 ) } ), MakeNode( "Matrix", { MakeDoubles( MakeTranslationValues( 0, 3, 0 ) ) } ) } ) } ) );

	FbxNode stopTime = MakeP( "LocalStop", "KTime", { FbxProperty::MakeInt64( AnimationClip::kTicksPerSecond ) } );
	objects.children.push_back( MakeNode( "AnimationStack", { FbxProperty::MakeInt64( 70 ), FbxProperty::MakeString( MakeName( "Fly", "AnimStack" ) ), FbxProperty::MakeString( "" ) }, { MakeNode( "Properties70", {}, { stopTime } ) } ) );
	objects.children.push_back( MakeNode( "AnimationLayer", { FbxProperty::MakeInt64( 71 ), FbxProperty::MakeString( MakeName( "BaseLayer", "AnimLayer" ) ), FbxProperty::MakeString( "" ) } ) );
	objects.children.push_back( MakeNode( "AnimationCurveNode", { FbxProperty::MakeInt64( 72 ), FbxProperty::MakeString( MakeName( "T", "AnimCurveNode" ) ), FbxProperty::MakeString( "" ) }, { MakeNode( "Properties70", {}, { MakeP( "d|X", "Number", { FbxProperty::MakeDouble( 0.0 ) } ), MakeP( "d|Y", "Number", { FbxProperty::MakeDouble( 3.0 ) } ), MakeP( "d|Z", "Number", { FbxProperty::MakeDouble( 0.0 ) } ) } ) } ) );
	objects.children.push_back( MakeNode( "AnimationCurve", { FbxProperty::MakeInt64( 73 ), FbxProperty::MakeString( MakeName( "", "AnimCurve" ) ), FbxProperty::MakeString( "" ) }, { MakeNode( "Default", { FbxProperty::MakeDouble( 0.0 ) } ), MakeNode( "KeyTime", { MakeInt64s( { 0, AnimationClip::kTicksPerSecond } ) } ), MakeNode( "KeyValueFloat", { MakeFloats( { 0.0f, 2.0f } ) } ), MakeNode( "KeyAttrFlags", { MakeInts( { 260 } ) } ), MakeNode( "KeyAttrDataFloat", { MakeFloats( { 0.0f, 0.0f, 0.0f, 0.0f } ) } ), MakeNode( "KeyAttrRefCount", { MakeInts( { 2 } ) } ) } ) );

	// Note: Definitions count the third model, as a file the FBX SDK wrote would
	FbxNode& definitions                                                = *document.FindNode( "Definitions" );
	definitions.FindChild( "Count" )->properties[0].integer             = 7;
	definitions.children[1].FindChild( "Count" )->properties[0].integer = 3;

	for( FbxNode link : { MakeLink( "OO", 12, 11 ), MakeLink( "OO", 50, 20 ), MakeLink( "OO", 51, 50 ), MakeLink( "OO", 12, 51 ), MakeLink( "OO", 71, 70 ), MakeLink( "OO", 72, 71 ), MakeLink( "OP", 72, 12, "Lcl Translation" ), MakeLink( "OP", 73, 72, "d|X" ) } )
	{
		links.children.push_back( link );
	}
	return document;
}

// Note: The skinned square with its bone turned in ZYX and the clip turning it around Z, or sliding the pre-rotated
// square when bAnimateSquare
FbxDocument MakeAnimatedFbx( bool bAnimateSquare )
{
	FbxDocument document = MakeSkinnedFbx();
	FbxNode&    objects  = *document.FindNode( "Objects" );
	for( FbxNode& object : objects.children )
	{
		if( object.name == "Model" && object.properties[0].integer == 12 )
		{
			object.children.push_back( MakeNode( "Properties70", {}, { MakeP( "RotationOrder", "enum", { FbxProperty::MakeInt32( 5 ) } ) } ) );
		}
	}
	for( FbxNode& link : document.FindNode( "Connections" )->children )
	{
		if( link.properties[0].bytes == "OP" && link.properties[1].integer == 72 )
		{
			link.properties[2].integer = bAnimateSquare ? 10 : 12;
			link.properties[3].bytes   = bAnimateSquare ? "Lcl Translation" : "Lcl Rotation";
		}
	}
	return document;
}

ModelAsset ImportDocument( const FbxDocument& document, const ScopedTempDir& directory, const std::string& name = "small.fbx" )
{
	const std::string path = directory.PathTo( name );
	EXPECT_TRUE( document.Write( path ) );

	ModelAsset asset;
	EXPECT_TRUE( FbxFile::Import( path, asset ) );
	return asset;
}

ModelAsset WriteAndRead( const ModelAsset& asset, const ScopedTempDir& directory, FbxDocument* outDocument = nullptr )
{
	const std::string path = directory.PathTo( "saved.fbx" );
	EXPECT_TRUE( FbxFile::Export( path, asset ) );
	if( outDocument != nullptr )
	{
		EXPECT_TRUE( FbxDocument::Read( path, *outDocument ) );
	}

	ModelAsset loaded;
	EXPECT_TRUE( FbxFile::Import( path, loaded ) );
	return loaded;
}

Vec3 Apply( const Matrix44& matrix, const Vec3& point )
{
	return Vec3( matrix * Vec4( point, 1.0f ) );
}

bool IsCloseMatrix( const Matrix44& a, const Matrix44& b, float epsilon )
{
	for( int column = 0; column < 4; ++column )
	{
		if( !IsClose( a.col[column], b.col[column], epsilon ) )
			return false;
	}
	return true;
}

i64 CountObjects( const FbxDocument& document, const std::string& kind )
{
	const std::vector<FbxNode>& objects = document.FindNode( "Objects" )->children;
	return std::count_if( objects.begin(), objects.end(), [&kind]( const FbxNode& object ) { return object.name == kind; } );
}

i64 GetDefinitionCount( const FbxDocument& document, const std::string& kind )
{
	for( const FbxNode& type : document.FindNode( "Definitions" )->children )
	{
		if( type.name == "ObjectType" && type.properties[0].bytes == kind )
			return type.FindChild( "Count" )->properties[0].integer;
	}
	return -1;
}

const AnimationClip::Channel* FindChannel( const AnimationClip::Layer& layer, u32 bone, AnimationClip::Target target )
{
	for( const AnimationClip::Channel& channel : layer.channels )
	{
		if( channel.bone == bone && channel.target == target )
			return &channel;
	}
	return nullptr;
}

void ExpectSameGeometry( const PolygonMesh& actual, const PolygonMesh& expected )
{
	ASSERT_EQ( actual.positions.size(), expected.positions.size() );
	for( u64 i = 0; i < expected.positions.size(); ++i )
	{
		EXPECT_TRUE( actual.positions[i] == expected.positions[i] ) << "position " << i;
	}
	ASSERT_EQ( actual.normals.size(), expected.normals.size() );
	for( u64 i = 0; i < expected.normals.size(); ++i )
	{
		EXPECT_TRUE( actual.normals[i] == expected.normals[i] ) << "normal " << i;
	}
	ASSERT_EQ( actual.uvs.size(), expected.uvs.size() );
	for( u64 i = 0; i < expected.uvs.size(); ++i )
	{
		EXPECT_TRUE( actual.uvs[i] == expected.uvs[i] ) << "uv " << i;
	}
	ASSERT_EQ( actual.vertices.size(), expected.vertices.size() );
	for( u64 i = 0; i < expected.vertices.size(); ++i )
	{
		EXPECT_EQ( actual.vertices[i].position, expected.vertices[i].position ) << "vertex " << i;
		EXPECT_EQ( actual.vertices[i].normal, expected.vertices[i].normal ) << "vertex " << i;
		EXPECT_EQ( actual.vertices[i].uv, expected.vertices[i].uv ) << "vertex " << i;
	}
	ASSERT_EQ( actual.polygons.size(), expected.polygons.size() );
	for( u64 i = 0; i < expected.polygons.size(); ++i )
	{
		EXPECT_EQ( actual.polygons[i].vertexCount, expected.polygons[i].vertexCount ) << "polygon " << i;
		EXPECT_EQ( actual.polygons[i].materialSlot, expected.polygons[i].materialSlot ) << "polygon " << i;
	}
	EXPECT_EQ( actual.weights, expected.weights );
}

// Note: Rest places within epsilon, as angles go through Euler angles and back, the rest exactly
void ExpectSameAsset( const ModelAsset& actual, const ModelAsset& expected, float epsilon = 1e-5f )
{
	EXPECT_TRUE( IsCloseMatrix( actual.skeleton.rootMatrix, expected.skeleton.rootMatrix, 1e-6f ) );
	EXPECT_DOUBLE_EQ( actual.animationLib.frameRate, expected.animationLib.frameRate );

	ASSERT_EQ( actual.GetBoneCount(), expected.GetBoneCount() );
	for( u32 bone = 0; bone < expected.GetBoneCount(); ++bone )
	{
		SCOPED_TRACE( "bone " + expected.skeleton.bones[bone].name );
		EXPECT_EQ( actual.skeleton.bones[bone].name, expected.skeleton.bones[bone].name );
		EXPECT_EQ( actual.skeleton.bones[bone].parent, expected.skeleton.bones[bone].parent );
		EXPECT_EQ( actual.bones[bone].bJoint, expected.bones[bone].bJoint );
		EXPECT_EQ( actual.bones[bone].bBound, expected.bones[bone].bBound );
		EXPECT_TRUE( IsCloseMatrix( actual.bones[bone].bindMatrix, expected.bones[bone].bindMatrix, 0.0f ) );
		EXPECT_TRUE( IsCloseMatrix( actual.GetBoneMatrix( bone ), expected.GetBoneMatrix( bone ), epsilon ) );
	}

	ASSERT_EQ( actual.meshes.size(), expected.meshes.size() );
	for( u64 i = 0; i < expected.meshes.size(); ++i )
	{
		SCOPED_TRACE( "mesh " + expected.meshes[i].name );
		EXPECT_EQ( actual.meshes[i].name, expected.meshes[i].name );
		EXPECT_EQ( actual.meshes[i].bone, expected.meshes[i].bone );
		ExpectSameGeometry( actual.meshes[i].geometry, expected.meshes[i].geometry );
		ASSERT_EQ( actual.meshes[i].skin.bones.size(), expected.meshes[i].skin.bones.size() );
		for( u64 bone = 0; bone < expected.meshes[i].skin.bones.size(); ++bone )
		{
			EXPECT_EQ( actual.meshes[i].skin.bones[bone].bone, expected.meshes[i].skin.bones[bone].bone );
			EXPECT_TRUE( IsCloseMatrix( actual.meshes[i].skin.bones[bone].meshBindMatrix, expected.meshes[i].skin.bones[bone].meshBindMatrix, 0.0f ) );
			EXPECT_TRUE( IsCloseMatrix( actual.meshes[i].skin.bones[bone].boneBindMatrix, expected.meshes[i].skin.bones[bone].boneBindMatrix, 0.0f ) );
		}
	}

	ASSERT_EQ( actual.materials.size(), expected.materials.size() );
	for( const MaterialData& material : expected.materials )
	{
		SCOPED_TRACE( "material " + material.name );
		const MaterialData* found = actual.FindMaterial( material.name );
		ASSERT_NE( found, nullptr );
		EXPECT_TRUE( IsClose( Vec3( found->diffuseColor.r, found->diffuseColor.g, found->diffuseColor.b ), Vec3( material.diffuseColor.r, material.diffuseColor.g, material.diffuseColor.b ), 1e-6f ) );
		EXPECT_TRUE( found->GetEmissiveColor() == material.GetEmissiveColor() );
		EXPECT_FLOAT_EQ( found->shininess, material.shininess );
		EXPECT_EQ( found->diffuseTexture, material.diffuseTexture );
		EXPECT_EQ( found->opacityTexture, material.opacityTexture );
		EXPECT_EQ( found->emissiveTexture, material.emissiveTexture );
		EXPECT_EQ( found->normalTexture, material.normalTexture );
	}

	ASSERT_EQ( actual.animationLib.clips.size(), expected.animationLib.clips.size() );
	for( u64 clip = 0; clip < expected.animationLib.clips.size(); ++clip )
	{
		const AnimationClip& a = actual.animationLib.clips[clip];
		const AnimationClip& e = expected.animationLib.clips[clip];
		SCOPED_TRACE( "clip " + e.name );
		EXPECT_EQ( a.name, e.name );
		EXPECT_EQ( a.start, e.start );
		EXPECT_EQ( a.stop, e.stop );
		ASSERT_EQ( a.layers.size(), e.layers.size() );
		for( u64 layer = 0; layer < e.layers.size(); ++layer )
		{
			EXPECT_EQ( a.layers[layer].name, e.layers[layer].name );
			ASSERT_EQ( a.layers[layer].channels.size(), e.layers[layer].channels.size() );
			for( const AnimationClip::Channel& channel : e.layers[layer].channels )
			{
				const AnimationClip::Channel* found = FindChannel( a.layers[layer], channel.bone, channel.target );
				ASSERT_NE( found, nullptr ) << "bone " << channel.bone;
				EXPECT_EQ( found->rotationOrder, channel.rotationOrder );
				EXPECT_TRUE( IsClose( found->defaultValue, channel.defaultValue, 1e-6f ) );
				for( int axis = 0; axis < 3; ++axis )
				{
					ASSERT_EQ( found->curves[axis].has_value(), channel.curves[axis].has_value() );
					if( channel.curves[axis].has_value() )
					{
						EXPECT_FLOAT_EQ( found->curves[axis]->defaultValue, channel.curves[axis]->defaultValue );
						EXPECT_EQ( found->curves[axis]->keys, channel.curves[axis]->keys );
					}
				}
			}
		}
	}
}

PolygonMesh MakeTriangle( const std::string& slot )
{
	PolygonMesh triangle;
	triangle.positions = { Vec3::V_Zero, Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	triangle.vertices  = { PolygonVertex{ 0 }, PolygonVertex{ 1 }, PolygonVertex{ 2 } };
	triangle.polygons  = { Polygon{ 0, 3, slot } };
	return triangle;
}

// Note: Made in code, a skinned triangle on an arm of two joints under a group, with a clip turning the elbow
ModelAsset MakeArm()
{
	ModelAsset asset;
	const u32  group    = asset.AddBone( "Group", ModelAsset::kNoIndex, Transform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ) );
	const u32  shoulder = asset.AddBone( "Shoulder", group, Transform(), true );
	const u32  elbow    = asset.AddBone( "Elbow", shoulder, Transform( Vec3( 2.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ), true );
	const u32  mesh     = asset.AddMesh( "Skin", MakeTriangle( "Flesh" ), group );

	for( const u32 bone : { shoulder, elbow } )
	{
		asset.bones[bone].bBound     = true;
		asset.bones[bone].bindMatrix = asset.GetBoneMatrix( bone );
		asset.meshes[mesh].skin.bones.push_back( ModelAsset::SkinBone{ bone, asset.GetBoneMatrix( bone ).Inverse() * asset.GetMeshMatrix( mesh ), asset.GetBoneMatrix( bone ) } );
	}
	asset.meshes[mesh].geometry.weights = { { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 0.5f }, VertexWeight{ 1, 0.5f } }, { VertexWeight{ 1, 1.0f } } };

	MaterialData flesh;
	flesh.name           = "Flesh";
	flesh.diffuseColor   = Color( 0.5f, 0.25f, 0.125f );
	flesh.shininess      = 8.0f;
	flesh.diffuseTexture = "textures/skin.png";
	flesh.normalTexture  = "skin_normal.png";
	asset.materials.push_back( flesh );

	AnimationClip::Channel bend;
	bend.bone          = elbow;
	bend.target        = AnimationClip::Target::Rotation;
	bend.rotationOrder = EulerOrder::ZYX;
	bend.curves[2]     = AnimationClip::Curve{ 0.0f, { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto }, AnimationClip::Key{ AnimationClip::kTicksPerSecond, 90.0f, AnimationClip::Key::kLinear } } };

	AnimationClip clip;
	clip.name = "Bend";
	clip.stop = AnimationClip::kTicksPerSecond;
	clip.layers.push_back( AnimationClip::Layer{ "BaseLayer", { bend } } );
	asset.animationLib.clips.push_back( clip );
	asset.animationLib.frameRate = 24.0;
	return asset;
}

// Note: Every bone's object matrix through the clip, sampled at its frames and between them
float GetPoseDistance( const ModelAsset& a, const ModelAsset& b, u64 clip )
{
	float           distance = 0.0f;
	const double    length   = a.animationLib.clips[clip].GetLength();
	Skeleton        poseA;
	Skeleton        poseB;
	for( int step = 0; step <= 48; ++step )
	{
		a.animationLib.Sample( &a.animationLib.clips[clip], length * step / 48.0, a.skeleton, poseA );
		b.animationLib.Sample( &b.animationLib.clips[clip], length * step / 48.0, b.skeleton, poseB );
		poseA.Pose( a.skeleton );
		poseB.Pose( b.skeleton );
		for( u32 bone = 0; bone < poseA.GetBoneCount(); ++bone )
		{
			for( int column = 0; column < 4; ++column )
			{
				distance = std::max( distance, sqrtf( Vec4( poseA.GetObjectMatrix( bone ).col[column] - poseB.GetObjectMatrix( bone ).col[column] ).LengthSq() ) );
			}
		}
	}
	return distance;
}

std::string GetPhoenixPath()
{
	return std::string( GAIA3_SAMPLE_ASSETS_PATH ) + "phoenix-bird/source/fly.fbx";
}
} // namespace

TEST( FbxFileImportTests, ModelsBecomeBonesUnderTheirParents )
{
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeSmallFbx(), directory );

	ASSERT_EQ( asset.GetBoneCount(), 2u );
	const u32 square = asset.FindBone( "Square" );
	const u32 group  = asset.FindBone( "Group" );
	ASSERT_NE( square, ModelAsset::kNoIndex );
	EXPECT_EQ( asset.skeleton.bones[square].parent, group );
	EXPECT_EQ( asset.skeleton.bones[group].parent, SkeletonData::kNoParent );
	EXPECT_FALSE( asset.bones[square].bJoint );
	EXPECT_FALSE( asset.bones[group].bJoint );

	ASSERT_EQ( asset.meshes.size(), 1u );
	EXPECT_EQ( asset.meshes[0].bone, square );
	EXPECT_EQ( asset.meshes[0].name, "Square" );
}

TEST( FbxFileImportTests, TransformsFollowTheFbxFormula )
{
	// Note: Pre-rotation -90 around X takes up to back, the group's quarter turn takes X to -Z
	ScopedTempDir    directory;
	const ModelAsset asset  = ImportDocument( MakeSmallFbx(), directory );
	const u32        square = asset.FindBone( "Square" );

	EXPECT_TRUE( IsClose( Apply( asset.GetBoneMatrix( square ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( -1.0f, 0.0f, -1.0f ), 1e-5f ) );
}

TEST( FbxFileImportTests, PreRotationsAreBakedIntoTheBonesTransform )
{
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeSmallFbx(), directory );
	const Transform& rest  = asset.skeleton.bones[asset.FindBone( "Square" )].defaultTransform;

	EXPECT_TRUE( IsClose( rest.position, Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( Apply( rest.ToMatrix44(), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, -1.0f ), 1e-5f ) );
}

TEST( FbxFileImportTests, GeometryKeepsItsVerticesNormalsUVsAndMaterials )
{
	ScopedTempDir      directory;
	const ModelAsset   asset = ImportDocument( MakeSmallFbx(), directory );
	const PolygonMesh& mesh  = asset.meshes[0].geometry;

	ASSERT_EQ( mesh.positions.size(), 4u );
	ASSERT_EQ( mesh.polygons.size(), 2u );
	EXPECT_EQ( mesh.polygons[1].firstVertex, 3u );
	EXPECT_EQ( mesh.vertices[5].position, 3u );
	EXPECT_EQ( mesh.vertices[5].uv, 3u );
	EXPECT_EQ( mesh.vertices[5].normal, 5u );
	EXPECT_TRUE( mesh.uvs[2] == Vec2( 1.0f, 1.0f ) );
	EXPECT_EQ( mesh.polygons[0].materialSlot, "Stone" );
	EXPECT_EQ( mesh.polygons[1].materialSlot, "Wood" );
}

TEST( FbxFileImportTests, MaterialsTakeTheirColoursAndTextures )
{
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeSmallFbx(), directory );

	ASSERT_EQ( asset.materials.size(), 2u );
	const MaterialData* stone = asset.FindMaterial( "Stone" );
	const MaterialData* wood  = asset.FindMaterial( "Wood" );
	ASSERT_NE( stone, nullptr );
	ASSERT_NE( wood, nullptr );

	EXPECT_EQ( stone->diffuseTexture, "bricks.png" );
	EXPECT_TRUE( stone->diffuseColor == Color::V_White );
	EXPECT_TRUE( wood->diffuseColor == Color( 0.5f, 0.25f, 0.0f ) );
	EXPECT_TRUE( wood->GetEmissiveColor() == Color::V_Black );
}

TEST( FbxFileImportTests, AxesAndUnitsBecomeTheRootMatrix )
{
	// Note: 100 up the file's Z is a metre up the engine's Y
	FbxDocument document = MakeSmallFbx();
	FbxNode&    settings = document.FindNode( "GlobalSettings" )->children[0];
	settings.children    = { MakeP( "UpAxis", "int", { FbxProperty::MakeInt32( 2 ) } ), MakeP( "FrontAxis", "int", { FbxProperty::MakeInt32( 1 ) } ), MakeP( "FrontAxisSign", "int", { FbxProperty::MakeInt32( -1 ) } ), MakeP( "UnitScaleFactor", "double", { FbxProperty::MakeDouble( 1.0 ) } ) };

	ScopedTempDir    directory;
	const Matrix44   root = ImportDocument( document, directory ).skeleton.rootMatrix;

	EXPECT_TRUE( IsClose( Apply( root, Vec3( 0.0f, 0.0f, 100.0f ) ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Apply( root, Vec3( 0.0f, 100.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Apply( root, Vec3( 100.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( FbxFileImportTests, UnitsOrAxesThatSquashTheModelFallBackToCentimetres )
{
	FbxDocument document = MakeSmallFbx();
	FbxNode&    settings = document.FindNode( "GlobalSettings" )->children[0];
	settings.children    = { MakeP( "UnitScaleFactor", "double", { FbxProperty::MakeDouble( 0.0 ) } ) };

	ScopedTempDir    directory;
	LogCapture       log;
	const ModelAsset flat = ImportDocument( document, directory );
	EXPECT_TRUE( IsClose( Apply( flat.skeleton.rootMatrix, Vec3( 100.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( log.Contains( "warning: FbxFile: a unit scale of 0" ) );

	// Note: Up and front on the same axis leave one engine axis with nothing
	settings.children         = { MakeP( "UpAxis", "int", { FbxProperty::MakeInt32( 1 ) } ), MakeP( "FrontAxis", "int", { FbxProperty::MakeInt32( 1 ) } ) };
	const ModelAsset sameAxes = ImportDocument( document, directory );
	EXPECT_TRUE( sameAxes.skeleton.rootMatrix.IsInvertible() );
}

TEST( FbxFileImportTests, SkinsBindPosesAndAnimationsAreRead )
{
	ScopedTempDir    directory;
	const ModelAsset asset  = ImportDocument( MakeSkinnedFbx(), directory );
	const u32        bone   = asset.FindBone( "Bone" );
	const u32        square = asset.FindBone( "Square" );
	ASSERT_NE( bone, ModelAsset::kNoIndex );
	EXPECT_TRUE( asset.bones[bone].bJoint );
	EXPECT_FALSE( asset.bones[square].bJoint );

	const ModelAsset::Skin& skin = asset.meshes[0].skin;
	ASSERT_EQ( skin.bones.size(), 1u );
	EXPECT_EQ( skin.bones[0].bone, bone );
	EXPECT_TRUE( IsClose( Vec3( skin.bones[0].boneBindMatrix.col[3] ), Vec3( 0.0f, 3.0f, 0.0f ), 1e-6f ) );

	const PolygonMesh& mesh = asset.meshes[0].geometry;
	ASSERT_EQ( mesh.weights.size(), 4u );
	EXPECT_FLOAT_EQ( mesh.weights[3][0].weight, 0.25f );
	EXPECT_TRUE( asset.bones[bone].bBound );
	EXPECT_TRUE( IsClose( Vec3( asset.bones[bone].bindMatrix.col[3] ), Vec3( 0.0f, 3.0f, 0.0f ), 1e-6f ) );
	EXPECT_FALSE( asset.bones[square].bBound );

	ASSERT_EQ( asset.animationLib.clips.size(), 1u );
	const AnimationClip& clip = asset.animationLib.clips[0];
	EXPECT_EQ( clip.name, "Fly" );
	EXPECT_DOUBLE_EQ( clip.GetLength(), 1.0 );
	ASSERT_EQ( clip.layers.size(), 1u );
	ASSERT_EQ( clip.layers[0].channels.size(), 1u );
	const AnimationClip::Channel& channel = clip.layers[0].channels[0];
	EXPECT_EQ( channel.bone, bone );
	EXPECT_EQ( channel.target, AnimationClip::Target::Position );
	EXPECT_FLOAT_EQ( channel.defaultValue.y, 3.0f );
	ASSERT_TRUE( channel.curves[0].has_value() );
	EXPECT_FALSE( channel.curves[1].has_value() );
	ASSERT_EQ( channel.curves[0]->keys.size(), 2u );
	EXPECT_EQ( channel.curves[0]->keys[1].time, AnimationClip::kTicksPerSecond );
	EXPECT_FLOAT_EQ( channel.curves[0]->keys[1].value, 2.0f );
	EXPECT_EQ( channel.curves[0]->keys[1].flags, 260 );
}

TEST( FbxFileImportTests, APlainBoneKeepsItsCurvesAndRotationOrder )
{
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeAnimatedFbx( false ), directory );

	const std::vector<AnimationClip::Channel>& channels = asset.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].target, AnimationClip::Target::Rotation );
	EXPECT_EQ( channels[0].rotationOrder, EulerOrder::ZYX );
	ASSERT_EQ( channels[0].curves[0]->keys.size(), 2u );
	EXPECT_EQ( channels[0].curves[0]->keys[1].flags, 260 );
}

TEST( FbxFileImportTests, ABoneWithPivotsOrPreRotationsIsBakedOnceAFrame )
{
	// Note: The square's translation slides 0 to 2 along X, 3 up where the curve node holds it, under its pre-rotation, at 30 frames a second
	ScopedTempDir    directory;
	const ModelAsset asset  = ImportDocument( MakeAnimatedFbx( true ), directory );
	const u32        square = asset.FindBone( "Square" );

	const std::vector<AnimationClip::Channel>& channels = asset.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 3u );
	for( const AnimationClip::Channel& channel : channels )
	{
		EXPECT_EQ( channel.bone, square );
		for( const std::optional<AnimationClip::Curve>& curve : channel.curves )
		{
			ASSERT_TRUE( curve.has_value() );
			EXPECT_EQ( curve->keys.size(), 31u );
			EXPECT_EQ( curve->keys.back().flags, AnimationClip::Key::kLinear );
		}
	}

	Skeleton skeleton;
	asset.animationLib.Sample( &asset.animationLib.clips[0], 0.5, asset.skeleton, skeleton );
	EXPECT_TRUE( IsClose( skeleton.GetLocalPosition( square ), Vec3( 1.0f, 3.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( skeleton.GetLocalRotation( square ).Rotate( Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-5f ) );
}

TEST( FbxFileImportTests, AnimatedBonesMoveTheirVertices )
{
	// Note: The group's quarter turn takes X to -Z
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeSkinnedFbx(), directory );
	ModelData        data;
	asset.BuildModelData( data );
	ASSERT_FALSE( data.skeletonData.IsEmpty() );

	Skeleton skeleton;
	data.animationLib.Sample( &data.animationLib.clips[0], 0.0, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	const SkeletonPose start = BuildTestPose( skeleton, data.palette );
	data.animationLib.Sample( &data.animationLib.clips[0], 1.0, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	const SkeletonPose end = BuildTestPose( skeleton, data.palette );

	const Vec3 moved = Vec3( asset.GetBoneMatrix( asset.FindBone( "Group" ) ) * Vec4( 2.0f, 0.0f, 0.0f, 0.0f ) );
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		const u32  entry = data.boneIndices[vertex][0];
		const Vec3 from  = Apply( start.matrices[entry], data.positions[vertex] );
		const Vec3 to    = Apply( end.matrices[entry], data.positions[vertex] );
		EXPECT_FLOAT_EQ( data.boneWeights[vertex].x, 1.0f );
		EXPECT_TRUE( IsClose( to - from, moved, 1e-4f ) ) << vertex;
	}
}

TEST( FbxFileExportTests, AReadModelComesBackTheSame )
{
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeSmallFbx(), directory );
	ExpectSameAsset( WriteAndRead( asset, directory ), asset );
}

TEST( FbxFileExportTests, SkinsBindPosesAndKeysComeBackExactly )
{
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeAnimatedFbx( false ), directory );
	ExpectSameAsset( WriteAndRead( asset, directory ), asset );
}

TEST( FbxFileExportTests, AModelMadeInCodeComesBackTheSame )
{
	ScopedTempDir    directory;
	const ModelAsset asset  = MakeArm();
	const ModelAsset loaded = WriteAndRead( asset, directory );

	// Note: A texture is found by its file name wherever it was, and replaces the colour it is connected to
	ModelAsset expected                  = asset;
	expected.materials[0].diffuseTexture = "skin.png";
	expected.materials[0].diffuseColor   = Color::V_White;
	ExpectSameAsset( loaded, expected );
	EXPECT_LT( GetPoseDistance( loaded, asset, 0 ), 1e-5f );
}

TEST( FbxFileExportTests, EditedWeightsBindsAndKeysAreSaved )
{
	ScopedTempDir directory;
	ModelAsset    asset                                 = ImportDocument( MakeSkinnedFbx(), directory );
	PolygonMesh&  mesh                                  = asset.meshes[0].geometry;
	mesh.weights[1]                                     = {};
	mesh.weights[2][0].weight                           = 0.75f;
	asset.meshes[0].skin.bones[0].boneBindMatrix.col[3] = Vec4( 0.0f, 4.0f, 0.0f, 1.0f );
	AnimationClip::Curve& curve                         = *asset.animationLib.clips[0].layers[0].channels[0].curves[0];
	curve.keys[1].value                                 = 5.0f;
	curve.keys.push_back( AnimationClip::Key{ AnimationClip::kTicksPerSecond * 2, 1.0f, 8456, { 1.0f, 0.0f, 0.0f, 0.0f } } );
	asset.animationLib.clips[0].stop = AnimationClip::kTicksPerSecond * 2;

	ExpectSameAsset( WriteAndRead( asset, directory ), asset );
}

TEST( FbxFileExportTests, TheDocumentIsLaidOutAsTheFbxSdkWritesIt )
{
	ScopedTempDir directory;
	FbxDocument   document;
	WriteAndRead( MakeArm(), directory, &document );

	EXPECT_EQ( document.version, 7400u );
	for( const char* name : { "FBXHeaderExtension", "FileId", "CreationTime", "Creator", "GlobalSettings", "Documents", "References", "Definitions", "Objects", "Connections", "Takes" } )
	{
		EXPECT_NE( document.FindNode( name ), nullptr ) << name;
	}

	// Note: Joints have a skeleton attribute, the group a null one, the mesh's model its geometry
	EXPECT_EQ( CountObjects( document, "Model" ), 4 );
	EXPECT_EQ( CountObjects( document, "NodeAttribute" ), 3 );
	EXPECT_EQ( CountObjects( document, "Geometry" ), 1 );
	EXPECT_EQ( CountObjects( document, "Deformer" ), 3 );
	EXPECT_EQ( CountObjects( document, "Pose" ), 1 );
	EXPECT_EQ( CountObjects( document, "Texture" ), 2 );
	EXPECT_EQ( CountObjects( document, "Video" ), 2 );
	EXPECT_EQ( CountObjects( document, "AnimationCurve" ), 1 );

	i64 total = 0;
	for( const FbxNode& type : document.FindNode( "Definitions" )->children )
	{
		if( type.name == "ObjectType" && type.properties[0].bytes != "GlobalSettings" )
		{
			EXPECT_EQ( type.FindChild( "Count" )->properties[0].integer, CountObjects( document, type.properties[0].bytes ) ) << type.properties[0].bytes;
		}
		total += type.name == "ObjectType" ? type.FindChild( "Count" )->properties[0].integer : 0;
	}
	EXPECT_EQ( document.FindNode( "Definitions" )->FindChild( "Count" )->properties[0].integer, total );

	// Note: Every connection joins objects the file has, or the scene's root
	std::vector<i64> ids = { 0 };
	for( const FbxNode& object : document.FindNode( "Objects" )->children )
	{
		ids.push_back( object.properties[0].integer );
	}
	for( const FbxNode& link : document.FindNode( "Connections" )->children )
	{
		EXPECT_NE( std::find( ids.begin(), ids.end(), link.properties[1].integer ), ids.end() );
		EXPECT_NE( std::find( ids.begin(), ids.end(), link.properties[2].integer ), ids.end() );
	}
}

TEST( FbxFileExportTests, WritingIsTheSameEveryTime )
{
	ScopedTempDir     directory;
	const ModelAsset  asset = MakeArm();
	const std::string first = directory.PathTo( "first.fbx" );
	const std::string again = directory.PathTo( "again.fbx" );
	ASSERT_TRUE( FbxFile::Export( first, asset ) );
	ASSERT_TRUE( FbxFile::Export( again, asset ) );

	FbxDocument a;
	FbxDocument b;
	ASSERT_TRUE( FbxDocument::Read( first, a ) );
	ASSERT_TRUE( FbxDocument::Read( again, b ) );
	EXPECT_TRUE( a == b );
}

TEST( FbxFileExportTests, RotationsInAnotherOrderAreTurnedToTheBones )
{
	// Note: The copy turns the elbow in XYZ, the bone is written in ZYX, so the copy is sampled once a frame
	ModelAsset    asset = MakeArm();
	AnimationClip copy  = asset.animationLib.clips[0];
	copy.name           = "Copy";
	copy.layers[0].channels[0].rotationOrder = EulerOrder::XYZ;
	copy.layers[0].channels[0].curves[0]     = copy.layers[0].channels[0].curves[2];
	asset.animationLib.clips.push_back( copy );

	ScopedTempDir    directory;
	const ModelAsset loaded = WriteAndRead( asset, directory );
	ASSERT_EQ( loaded.animationLib.clips.size(), 2u );

	const AnimationClip::Channel& turned = loaded.animationLib.clips[1].layers[0].channels[0];
	EXPECT_EQ( turned.rotationOrder, EulerOrder::ZYX );
	EXPECT_EQ( turned.curves[0]->keys.size(), 25u );
	EXPECT_EQ( loaded.animationLib.clips[0].layers[0].channels[0].curves[2]->keys, asset.animationLib.clips[0].layers[0].channels[0].curves[2]->keys );

	// Note: Straight between frames, so only near the curve
	EXPECT_LT( GetPoseDistance( loaded, asset, 0 ), 1e-5f );
	EXPECT_LT( GetPoseDistance( loaded, asset, 1 ), 1e-2f );
}

TEST( FbxFileExportTests, TheRootMatrixBecomesAxesAndUnits )
{
	FbxDocument document = MakeSmallFbx();
	FbxNode&    settings = document.FindNode( "GlobalSettings" )->children[0];
	settings.children    = { MakeP( "UpAxis", "int", { FbxProperty::MakeInt32( 2 ) } ), MakeP( "FrontAxis", "int", { FbxProperty::MakeInt32( 1 ) } ), MakeP( "FrontAxisSign", "int", { FbxProperty::MakeInt32( -1 ) } ), MakeP( "UnitScaleFactor", "double", { FbxProperty::MakeDouble( 2.54 ) } ) };

	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( document, directory );
	EXPECT_TRUE( IsCloseMatrix( WriteAndRead( asset, directory ).skeleton.rootMatrix, asset.skeleton.rootMatrix, 1e-7f ) );

	// Note: A root that turns part way keeps only its axes and size
	ModelAsset turned         = asset;
	turned.skeleton.rootMatrix = Transform( Vec3::V_Zero, QuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) ), Vec3::V_One ).ToMatrix44();
	LogCapture log;
	EXPECT_TRUE( WriteAndRead( turned, directory ).skeleton.rootMatrix.IsInvertible() );
	EXPECT_TRUE( log.Contains( "warning: FbxFile: the root matrix isn't an axis swap and a scale" ) );
}

TEST( FbxFileExportTests, FrameRatesBecomeTimeModes )
{
	ScopedTempDir directory;
	for( const double rate : { 24.0, 30.0, 60.0, 23.976, 15.0 } )
	{
		ModelAsset asset             = MakeArm();
		asset.animationLib.frameRate = rate;
		EXPECT_DOUBLE_EQ( WriteAndRead( asset, directory ).animationLib.frameRate, rate );
	}
}

TEST( FbxFileExportTests, TexturesAreWrittenOnceAndAGlowTextureKeepsItsStrength )
{
	ModelAsset   asset = MakeArm();
	MaterialData glow;
	glow.name            = "Glow";
	glow.diffuseTexture  = "skin.png";
	glow.emissiveTexture = "glow.png";
	asset.materials.push_back( glow );
	asset.AddMesh( "Lamp", MakeTriangle( "Glow" ) );

	ScopedTempDir    directory;
	FbxDocument      document;
	const ModelAsset loaded = WriteAndRead( asset, directory, &document );
	EXPECT_EQ( CountObjects( document, "Texture" ), 3 );
	EXPECT_EQ( CountObjects( document, "Video" ), 3 );
	ASSERT_NE( loaded.FindMaterial( "Glow" ), nullptr );
	EXPECT_EQ( loaded.FindMaterial( "Glow" )->emissiveTexture, "glow.png" );
	EXPECT_TRUE( loaded.FindMaterial( "Glow" )->GetEmissiveColor() == Color::V_White );
}

TEST( FbxFileExportTests, AMaterialTheAssetDoesntHaveIsWrittenByName )
{
	ModelAsset asset;
	asset.AddMesh( "Wall", MakeTriangle( "LibraryStone" ) );

	ScopedTempDir    directory;
	const ModelAsset loaded = WriteAndRead( asset, directory );
	EXPECT_EQ( loaded.meshes[0].geometry.polygons[0].materialSlot, "LibraryStone" );
	ASSERT_NE( loaded.FindMaterial( "LibraryStone" ), nullptr );
	EXPECT_TRUE( loaded.FindMaterial( "LibraryStone" )->diffuseColor == Color::V_White );
}

TEST( FbxFileExportTests, PolygonsWithoutAMaterialGetNone )
{
	ModelAsset asset;
	asset.AddMesh( "Plain", MakeTriangle( "" ) );

	ScopedTempDir    directory;
	FbxDocument      document;
	const ModelAsset loaded = WriteAndRead( asset, directory, &document );
	EXPECT_EQ( CountObjects( document, "Material" ), 0 );
	EXPECT_EQ( loaded.meshes[0].geometry.polygons[0].materialSlot, "" );
	EXPECT_TRUE( loaded.materials.empty() );
}

TEST( FbxFileExportTests, ASecondMeshOnABoneGetsAModelOfItsOwnUnderIt )
{
	ModelAsset asset = MakeArm();
	ModelAsset::Mesh second;
	second.name     = "Second";
	second.bone     = asset.meshes[0].bone;
	second.geometry = MakeTriangle( "Flesh" );
	asset.meshes.push_back( second );

	ScopedTempDir    directory;
	const ModelAsset loaded = WriteAndRead( asset, directory );
	ASSERT_EQ( loaded.meshes.size(), 2u );
	ASSERT_EQ( loaded.GetBoneCount(), asset.GetBoneCount() + 1 );
	EXPECT_EQ( loaded.meshes[1].name, "Second" );
	EXPECT_EQ( loaded.skeleton.bones[loaded.meshes[1].bone].parent, asset.meshes[0].bone );
	EXPECT_TRUE( IsCloseMatrix( loaded.GetMeshMatrix( 1 ), asset.GetMeshMatrix( 1 ), 1e-6f ) );
}

TEST( FbxFileTests, ThePhoenixReads )
{
	const std::string path = GetPhoenixPath();
	if( !std::filesystem::exists( path ) )
	{
		GTEST_SKIP() << "The phoenix sample isn't here";
	}

	ModelAsset asset;
	ASSERT_TRUE( FbxFile::Import( path, asset ) );

	EXPECT_EQ( asset.GetBoneCount(), 89u );
	ASSERT_EQ( asset.meshes.size(), 1u );
	EXPECT_EQ( asset.meshes[0].geometry.positions.size(), 3484u );
	EXPECT_EQ( asset.meshes[0].geometry.polygons.size(), 2267u );
	ASSERT_EQ( asset.materials.size(), 2u );
	EXPECT_EQ( asset.materials[0].diffuseTexture, "Tex_Ride_FengHuang_01a_D_A.tga" );
	EXPECT_FALSE( asset.materials[0].opacityTexture.empty() );
	EXPECT_TRUE( IsClose( Apply( asset.skeleton.rootMatrix, Vec3( 1000.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );

	ASSERT_EQ( asset.meshes[0].skin.bones.size(), 88u );
	const PolygonMesh& mesh = asset.meshes[0].geometry;
	ASSERT_EQ( mesh.weights.size(), mesh.positions.size() );
	for( u64 position = 0; position < mesh.weights.size(); ++position )
	{
		float total = 0.0f;
		for( const VertexWeight& weight : mesh.weights[position] )
		{
			total += weight.weight;
		}
		ASSERT_NEAR( total, 1.0f, 1e-3f ) << "position " << position;
	}

	u64 joints = 0;
	for( const ModelAsset::BoneDetails& bone : asset.bones )
	{
		joints += bone.bJoint ? 1 : 0;
		EXPECT_TRUE( bone.bBound );
	}
	EXPECT_EQ( joints, 88u );

	ASSERT_EQ( asset.animationLib.clips.size(), 1u );
	EXPECT_EQ( asset.animationLib.clips[0].name, "Take 001" );
	EXPECT_DOUBLE_EQ( asset.animationLib.frameRate, 30.0 );
	EXPECT_NEAR( asset.animationLib.clips[0].GetLength(), 3.333, 1e-3 );
	ASSERT_FALSE( asset.animationLib.clips[0].layers.empty() );
	EXPECT_EQ( asset.animationLib.clips[0].layers[0].channels.size(), 264u );
}

TEST( FbxFileTests, ThePhoenixFlies )
{
	const std::string path = GetPhoenixPath();
	if( !std::filesystem::exists( path ) )
	{
		GTEST_SKIP() << "The phoenix sample isn't here";
	}

	ModelAsset asset;
	ASSERT_TRUE( FbxFile::Import( path, asset ) );
	ModelData data;
	asset.BuildModelData( data );

	ASSERT_EQ( data.palette.entries.size(), 89u );
	ASSERT_EQ( data.boneIndices.size(), data.positions.size() );

	Skeleton skeleton;
	data.animationLib.Sample( &data.animationLib.clips[0], 0.0, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	const SkeletonPose start = BuildTestPose( skeleton, data.palette );
	data.animationLib.Sample( &data.animationLib.clips[0], data.animationLib.clips[0].GetLength() * 0.1, data.skeletonData, skeleton );
	skeleton.Pose( data.skeletonData );
	const SkeletonPose later = BuildTestPose( skeleton, data.palette );

	const AABB bounds = data.GetBoundingVolume();
	float      moved  = 0.0f;
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		const u32  entry = data.boneIndices[vertex][0];
		const Vec3 from  = Apply( start.matrices[entry], data.positions[vertex] );
		const Vec3 to    = Apply( later.matrices[entry], data.positions[vertex] );
		moved            = std::max( moved, sqrtf( ( to - from ).LengthSq() ) );
		ASSERT_LT( sqrtf( ( to - bounds.GetCenter() ).LengthSq() ), bounds.GetRadius() * 4.0f ) << vertex;
	}
	EXPECT_GT( moved, bounds.GetRadius() * 0.05f );
}

TEST( FbxFileTests, ThePhoenixComesBackTheSame )
{
	const std::string path = GetPhoenixPath();
	if( !std::filesystem::exists( path ) )
	{
		GTEST_SKIP() << "The phoenix sample isn't here";
	}

	ModelAsset asset;
	ASSERT_TRUE( FbxFile::Import( path, asset ) );

	// Note: Its one baked bone's keys are already linear ones a frame apart, they come back the same
	ScopedTempDir    directory;
	const ModelAsset loaded = WriteAndRead( asset, directory );
	ExpectSameAsset( loaded, asset, 1e-3f );
	EXPECT_LT( GetPoseDistance( loaded, asset, 0 ), 1e-5f );
}
