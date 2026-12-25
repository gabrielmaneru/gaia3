#include "testHelpers.h"
#include "testSkinning.h"

#include <core/animation/clipSampling.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/formats/fbxDocument.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/skeleton.h>

#include <algorithm>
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

// Note: A square with a pre-rotation, in a group turned 90 degrees around Y. Without bConnectWood, wood isn't one of its materials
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
	FbxNode texture = MakeNode( "Texture", { FbxProperty::MakeInt64( 40 ), FbxProperty::MakeString( MakeName( "bricks", "Texture" ) ), FbxProperty::MakeString( "" ) }, { MakeNode( "RelativeFilename", { FbxProperty::MakeString( "C:\\art\\testBricks.png" ) } ) } );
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

	// Note: The template counts a third model, like a file from the FBX SDK would
	FbxNode& definitions                                                = *document.FindNode( "Definitions" );
	definitions.FindChild( "Count" )->properties[0].integer             = 7;
	definitions.children[1].FindChild( "Count" )->properties[0].integer = 3;

	for( FbxNode link : { MakeLink( "OO", 12, 11 ), MakeLink( "OO", 50, 20 ), MakeLink( "OO", 51, 50 ), MakeLink( "OO", 12, 51 ), MakeLink( "OO", 71, 70 ), MakeLink( "OO", 72, 71 ), MakeLink( "OP", 72, 12, "Lcl Translation" ), MakeLink( "OP", 73, 72, "d|X" ) } )
	{
		links.children.push_back( link );
	}
	return document;
}

// Note: The skinned square, whose bone is turned in ZYX order and by the clip around Z. With bAnimateSquare, the clip moves the square with the
// pre-rotation instead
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

ModelSource ImportDocument( const FbxDocument& document, const ScopedTempDir& directory, const std::string& name = "testSmall.fbx" )
{
	const std::string path = directory.PathTo( name );
	EXPECT_TRUE( document.Write( path ) );

	ModelSource source;
	EXPECT_TRUE( FbxFile::Import( path, source ) );
	return source;
}

ModelSource WriteAndRead( const ModelSource& source, const ScopedTempDir& directory, FbxDocument* outDocument = nullptr )
{
	const std::string path = directory.PathTo( "testSaved.fbx" );
	EXPECT_TRUE( FbxFile::Export( path, source ) );
	if( outDocument != nullptr )
	{
		EXPECT_TRUE( FbxDocument::Read( path, *outDocument ) );
	}

	ModelSource loaded;
	EXPECT_TRUE( FbxFile::Import( path, loaded ) );
	return loaded;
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

// Note: The rest transforms are compared within epsilon, as they are saved as Euler angles. Everything else has to be equal
void ExpectSameSource( const ModelSource& actual, const ModelSource& expected, float epsilon = 1e-5f )
{
	EXPECT_TRUE( IsClose( actual.skeleton.rootMatrix, expected.skeleton.rootMatrix, 1e-6f ) );
	EXPECT_DOUBLE_EQ( actual.animationLib.frameRate, expected.animationLib.frameRate );

	ASSERT_EQ( actual.GetBoneCount(), expected.GetBoneCount() );
	for( u32 bone = 0; bone < expected.GetBoneCount(); ++bone )
	{
		SCOPED_TRACE( "bone " + expected.skeleton.bones[bone].name );
		EXPECT_EQ( actual.skeleton.bones[bone].name, expected.skeleton.bones[bone].name );
		EXPECT_EQ( actual.skeleton.bones[bone].parent, expected.skeleton.bones[bone].parent );
		EXPECT_EQ( actual.bones[bone].bJoint, expected.bones[bone].bJoint );
		EXPECT_EQ( actual.bones[bone].bBound, expected.bones[bone].bBound );
		EXPECT_TRUE( IsClose( actual.bones[bone].bindMatrix, expected.bones[bone].bindMatrix, 0.0f ) );
		EXPECT_TRUE( IsClose( actual.GetBoneMatrix( bone ), expected.GetBoneMatrix( bone ), epsilon ) );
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
			EXPECT_TRUE( IsClose( actual.meshes[i].skin.bones[bone].meshBindMatrix, expected.meshes[i].skin.bones[bone].meshBindMatrix, 0.0f ) );
			EXPECT_TRUE( IsClose( actual.meshes[i].skin.bones[bone].boneBindMatrix, expected.meshes[i].skin.bones[bone].boneBindMatrix, 0.0f ) );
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
		EXPECT_EQ( a.marks, e.marks );
		EXPECT_EQ( a.groundSpeed, e.groundSpeed );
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

// Note: A skinned triangle on an arm of two joints, in a group, with a clip that turns the elbow
ModelSource MakeArm()
{
	ModelSource source;
	const u32   group    = source.AddBone( "Group", ModelSource::kNoIndex, ScaledTransform( Vec3( 0.0f, 1.0f, 0.0f ), Quat(), Vec3::V_One ) );
	const u32   shoulder = source.AddBone( "Shoulder", group, ScaledTransform(), true );
	const u32   elbow    = source.AddBone( "Elbow", shoulder, ScaledTransform( Vec3( 2.0f, 0.0f, 0.0f ), Quat(), Vec3::V_One ), true );
	const u32   mesh     = source.AddMesh( "Skin", MakeTriangle( "Flesh" ), group );

	for( const u32 bone : { shoulder, elbow } )
	{
		source.bones[bone].bBound     = true;
		source.bones[bone].bindMatrix = source.GetBoneMatrix( bone );
		source.meshes[mesh].skin.bones.push_back( ModelSource::SkinBone{ bone, Inverse( source.GetBoneMatrix( bone ) ) * source.GetMeshMatrix( mesh ), source.GetBoneMatrix( bone ) } );
	}
	source.meshes[mesh].geometry.weights = { { VertexWeight{ 0, 1.0f } }, { VertexWeight{ 0, 0.5f }, VertexWeight{ 1, 0.5f } }, { VertexWeight{ 1, 1.0f } } };

	MaterialData flesh;
	flesh.name           = "Flesh";
	flesh.diffuseColor   = Color( 0.5f, 0.25f, 0.125f );
	flesh.shininess      = 8.0f;
	flesh.diffuseTexture = "textures/testSkin.png";
	flesh.normalTexture  = "testSkin_normal.png";
	source.materials.push_back( flesh );

	AnimationClip::Channel bend;
	bend.bone          = elbow;
	bend.target        = AnimationClip::Target::Rotation;
	bend.rotationOrder = EulerOrder::ZYX;
	bend.curves[2]     = AnimationClip::Curve{ 0.0f, { AnimationClip::Key{ 0, 0.0f, AnimationClip::Key::kCubic | AnimationClip::Key::kTangentAuto }, AnimationClip::Key{ AnimationClip::kTicksPerSecond, 90.0f, AnimationClip::Key::kLinear } } };

	AnimationClip clip;
	clip.name = "Bend";
	clip.stop = AnimationClip::kTicksPerSecond;
	clip.layers.push_back( AnimationClip::Layer{ "BaseLayer", { bend } } );
	source.animationLib.clips.push_back( clip );
	source.animationLib.frameRate = 24.0;
	return source;
}

// Note: The largest difference between the object matrices of all the bones during the clip, at its frames and between them
float GetPoseDistance( const ModelSource& a, const ModelSource& b, u64 clip )
{
	float        distance = 0.0f;
	const double length   = a.animationLib.clips[clip].GetLength();
	for( int step = 0; step <= 48; ++step )
	{
		const double   seconds = length * step / 48.0;
		const Skeleton poseA   = PoseTestSkeleton( &a.animationLib.clips[clip], seconds, a.skeleton );
		const Skeleton poseB   = PoseTestSkeleton( &b.animationLib.clips[clip], seconds, b.skeleton );
		for( u32 bone = 0; bone < poseA.GetBoneCount(); ++bone )
		{
			for( int column = 0; column < 4; ++column )
			{
				distance = std::max( distance, Vec4( poseA.GetObjectMatrix( bone ).col[column] - poseB.GetObjectMatrix( bone ).col[column] ).Length() );
			}
		}
	}
	return distance;
}

} // namespace

TEST( FbxFileImportTests, ModelsBecomeBonesUnderTheirParents )
{
	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( MakeSmallFbx(), directory );

	ASSERT_EQ( source.GetBoneCount(), 2u );
	const u32 square = source.FindBone( "Square" );
	const u32 group  = source.FindBone( "Group" );
	ASSERT_NE( square, ModelSource::kNoIndex );
	EXPECT_EQ( source.skeleton.bones[square].parent, group );
	EXPECT_EQ( source.skeleton.bones[group].parent, SkeletonData::kNoParent );
	EXPECT_FALSE( source.bones[square].bJoint );
	EXPECT_FALSE( source.bones[group].bJoint );

	ASSERT_EQ( source.meshes.size(), 1u );
	EXPECT_EQ( source.meshes[0].bone, square );
	EXPECT_EQ( source.meshes[0].name, "Square" );
}

TEST( FbxFileImportTests, TransformsFollowTheFbxFormula )
{
	// Note: The pre-rotation of -90 around X takes up to back, and the quarter turn of the group takes X to -Z
	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( MakeSmallFbx(), directory );
	const u32         square = source.FindBone( "Square" );

	EXPECT_TRUE( IsClose( TransformPoint( source.GetBoneMatrix( square ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( -1.0f, 0.0f, -1.0f ), 1e-5f ) );
}

TEST( FbxFileImportTests, PreRotationsAreBakedIntoTheBonesTransform )
{
	ScopedTempDir          directory;
	const ModelSource      source = ImportDocument( MakeSmallFbx(), directory );
	const ScaledTransform& rest   = source.skeleton.bones[source.FindBone( "Square" )].defaultTransform;

	EXPECT_TRUE( IsClose( rest.position, Vec3( 1.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( TransformPoint( GetMatrix44FromScaledTransform( rest ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, -1.0f ), 1e-5f ) );
}

TEST( FbxFileImportTests, GeometryKeepsItsVerticesNormalsUVsAndMaterials )
{
	ScopedTempDir      directory;
	const ModelSource  source = ImportDocument( MakeSmallFbx(), directory );
	const PolygonMesh& mesh   = source.meshes[0].geometry;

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

TEST( FbxFileImportTests, MaterialsTakeTheirColorsAndTextures )
{
	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( MakeSmallFbx(), directory );

	ASSERT_EQ( source.materials.size(), 2u );
	const MaterialData* stone = source.FindMaterial( "Stone" );
	const MaterialData* wood  = source.FindMaterial( "Wood" );
	ASSERT_NE( stone, nullptr );
	ASSERT_NE( wood, nullptr );

	EXPECT_EQ( stone->diffuseTexture, "testBricks.png" );
	EXPECT_TRUE( stone->diffuseColor == Color::V_White );
	EXPECT_TRUE( wood->diffuseColor == Color( 0.5f, 0.25f, 0.0f ) );
	EXPECT_TRUE( wood->GetEmissiveColor() == Color::V_Black );
}

TEST( FbxFileImportTests, AxesAndUnitsBecomeTheRootMatrix )
{
	// Note: 100 units along the file's Z are one meter along the engine's Y
	FbxDocument document = MakeSmallFbx();
	FbxNode&    settings = document.FindNode( "GlobalSettings" )->children[0];
	settings.children    = { MakeP( "UpAxis", "int", { FbxProperty::MakeInt32( 2 ) } ), MakeP( "FrontAxis", "int", { FbxProperty::MakeInt32( 1 ) } ), MakeP( "FrontAxisSign", "int", { FbxProperty::MakeInt32( -1 ) } ), MakeP( "UnitScaleFactor", "double", { FbxProperty::MakeDouble( 1.0 ) } ) };

	ScopedTempDir  directory;
	const Matrix44 root = ImportDocument( document, directory ).skeleton.rootMatrix;

	EXPECT_TRUE( IsClose( TransformPoint( root, Vec3( 0.0f, 0.0f, 100.0f ) ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( root, Vec3( 0.0f, 100.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( TransformPoint( root, Vec3( 100.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( FbxFileImportTests, UnitsOrAxesThatSquashTheModelFallBackToCentimeters )
{
	FbxDocument document = MakeSmallFbx();
	FbxNode&    settings = document.FindNode( "GlobalSettings" )->children[0];
	settings.children    = { MakeP( "UnitScaleFactor", "double", { FbxProperty::MakeDouble( 0.0 ) } ) };

	ScopedTempDir     directory;
	LogCapture        log;
	const ModelSource flat = ImportDocument( document, directory );
	EXPECT_TRUE( IsClose( TransformPoint( flat.skeleton.rootMatrix, Vec3( 100.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( log.Contains( "warning: FbxFile: a unit scale of 0" ) );

	// Note: Up and front are the same axis here, so one of the engine's axes has none
	settings.children          = { MakeP( "UpAxis", "int", { FbxProperty::MakeInt32( 1 ) } ), MakeP( "FrontAxis", "int", { FbxProperty::MakeInt32( 1 ) } ) };
	const ModelSource sameAxes = ImportDocument( document, directory );
	EXPECT_TRUE( sameAxes.skeleton.rootMatrix.IsInvertible() );
}

TEST( FbxFileImportTests, SkinsBindPosesAndAnimationsAreRead )
{
	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( MakeSkinnedFbx(), directory );
	const u32         bone   = source.FindBone( "Bone" );
	const u32         square = source.FindBone( "Square" );
	ASSERT_NE( bone, ModelSource::kNoIndex );
	EXPECT_TRUE( source.bones[bone].bJoint );
	EXPECT_FALSE( source.bones[square].bJoint );

	const ModelSource::Skin& skin = source.meshes[0].skin;
	ASSERT_EQ( skin.bones.size(), 1u );
	EXPECT_EQ( skin.bones[0].bone, bone );
	EXPECT_TRUE( IsClose( Vec3( skin.bones[0].boneBindMatrix.col[3] ), Vec3( 0.0f, 3.0f, 0.0f ), 1e-6f ) );

	const PolygonMesh& mesh = source.meshes[0].geometry;
	ASSERT_EQ( mesh.weights.size(), 4u );
	EXPECT_FLOAT_EQ( mesh.weights[3][0].weight, 0.25f );
	EXPECT_TRUE( source.bones[bone].bBound );
	EXPECT_TRUE( IsClose( Vec3( source.bones[bone].bindMatrix.col[3] ), Vec3( 0.0f, 3.0f, 0.0f ), 1e-6f ) );
	EXPECT_FALSE( source.bones[square].bBound );

	ASSERT_EQ( source.animationLib.clips.size(), 1u );
	const AnimationClip& clip = source.animationLib.clips[0];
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
	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( MakeAnimatedFbx( false ), directory );

	const std::vector<AnimationClip::Channel>& channels = source.animationLib.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 1u );
	EXPECT_EQ( channels[0].target, AnimationClip::Target::Rotation );
	EXPECT_EQ( channels[0].rotationOrder, EulerOrder::ZYX );
	ASSERT_EQ( channels[0].curves[0]->keys.size(), 2u );
	EXPECT_EQ( channels[0].curves[0]->keys[1].flags, 260 );
}

TEST( FbxFileImportTests, ABoneWithPivotsOrPreRotationsIsBakedOnceAFrame )
{
	// Note: The square moves from 0 to 2 along X, and stays 3 up, where its curve node has it. It has its pre-rotation, at 30 frames per second
	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( MakeAnimatedFbx( true ), directory );
	const u32         square = source.FindBone( "Square" );

	const std::vector<AnimationClip::Channel>& channels = source.animationLib.clips[0].layers[0].channels;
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

	const SkeletonPose pose = GetClipPose( source.animationLib.clips[0], 0.5, source.skeleton );
	EXPECT_TRUE( IsClose( pose.bones[square].position, Vec3( 1.0f, 3.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( pose.bones[square].rotation.Rotate( Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-5f ) );
}

TEST( FbxFileImportTests, AnimatedBonesMoveTheirVertices )
{
	// Note: The quarter turn of the group takes X to -Z
	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( MakeSkinnedFbx(), directory );
	ModelDefinition   definition;
	ModelDrawData     data;
	source.Build( definition, data );
	ASSERT_FALSE( definition.skeletonData.IsEmpty() );

	const AnimationLibrary& library = definition.animationLib;
	const MatrixPalette     start   = BuildTestPalette( PoseTestSkeleton( &library.clips[0], 0.0, definition.skeletonData ), definition.palette );
	const MatrixPalette     end     = BuildTestPalette( PoseTestSkeleton( &library.clips[0], 1.0, definition.skeletonData ), definition.palette );

	const Vec3 moved = Vec3( source.GetBoneMatrix( source.FindBone( "Group" ) ) * Vec4( 2.0f, 0.0f, 0.0f, 0.0f ) );
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		const u32  entry = data.boneIndices[vertex][0];
		const Vec3 from  = TransformPoint( start.matrices[entry], data.positions[vertex] );
		const Vec3 to    = TransformPoint( end.matrices[entry], data.positions[vertex] );
		EXPECT_FLOAT_EQ( data.boneWeights[vertex].x, 1.0f );
		EXPECT_TRUE( IsClose( to - from, moved, 1e-4f ) ) << vertex;
	}
}

TEST( FbxFileExportTests, AReadModelComesBackTheSame )
{
	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( MakeSmallFbx(), directory );
	ExpectSameSource( WriteAndRead( source, directory ), source );
}

TEST( FbxFileExportTests, SkinsBindPosesAndKeysComeBackExactly )
{
	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( MakeAnimatedFbx( false ), directory );
	ExpectSameSource( WriteAndRead( source, directory ), source );
}

TEST( FbxFileExportTests, AModelMadeInCodeComesBackTheSame )
{
	ScopedTempDir     directory;
	const ModelSource source = MakeArm();
	const ModelSource loaded = WriteAndRead( source, directory );

	// Note: Textures are found by file name in any folder, and replace the color that they are connected to
	ModelSource expected                 = source;
	expected.materials[0].diffuseTexture = "testSkin.png";
	expected.materials[0].diffuseColor   = Color::V_White;
	ExpectSameSource( loaded, expected );
	EXPECT_LT( GetPoseDistance( loaded, source, 0 ), 1e-5f );
}

TEST( FbxFileExportTests, EditedWeightsBindsAndKeysAreSaved )
{
	ScopedTempDir directory;
	ModelSource   source                                 = ImportDocument( MakeSkinnedFbx(), directory );
	PolygonMesh&  mesh                                   = source.meshes[0].geometry;
	mesh.weights[1]                                      = {};
	mesh.weights[2][0].weight                            = 0.75f;
	source.meshes[0].skin.bones[0].boneBindMatrix.col[3] = Vec4( 0.0f, 4.0f, 0.0f, 1.0f );
	AnimationClip::Curve& curve                          = *source.animationLib.clips[0].layers[0].channels[0].curves[0];
	curve.keys[1].value                                  = 5.0f;
	curve.keys.push_back( AnimationClip::Key{ AnimationClip::kTicksPerSecond * 2, 1.0f, 8456, { 1.0f, 0.0f, 0.0f, 0.0f } } );
	source.animationLib.clips[0].stop = AnimationClip::kTicksPerSecond * 2;

	ExpectSameSource( WriteAndRead( source, directory ), source );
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

	// Note: Joints have a skeleton attribute, the group has a null one, and the model of the mesh has its geometry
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

	// Note: Both ends of every connection have to be objects of the file, or the root of the scene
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
	const ModelSource source = MakeArm();
	const std::string first  = directory.PathTo( "testFirst.fbx" );
	const std::string again  = directory.PathTo( "testAgain.fbx" );
	ASSERT_TRUE( FbxFile::Export( first, source ) );
	ASSERT_TRUE( FbxFile::Export( again, source ) );

	FbxDocument a;
	FbxDocument b;
	ASSERT_TRUE( FbxDocument::Read( first, a ) );
	ASSERT_TRUE( FbxDocument::Read( again, b ) );
	EXPECT_TRUE( a == b );
}

TEST( FbxFileExportTests, RotationsInAnotherOrderAreTurnedToTheBones )
{
	// Note: The copy turns the elbow in XYZ, but the bone is written in ZYX, so the channel is sampled once a frame
	ModelSource   source                     = MakeArm();
	AnimationClip copy                       = source.animationLib.clips[0];
	copy.name                                = "Copy";
	copy.layers[0].channels[0].rotationOrder = EulerOrder::XYZ;
	copy.layers[0].channels[0].curves[0]     = copy.layers[0].channels[0].curves[2];
	source.animationLib.clips.push_back( copy );

	ScopedTempDir     directory;
	const ModelSource loaded = WriteAndRead( source, directory );
	ASSERT_EQ( loaded.animationLib.clips.size(), 2u );

	const AnimationClip::Channel& turned = loaded.animationLib.clips[1].layers[0].channels[0];
	EXPECT_EQ( turned.rotationOrder, EulerOrder::ZYX );
	EXPECT_EQ( turned.curves[0]->keys.size(), 25u );
	EXPECT_EQ( loaded.animationLib.clips[0].layers[0].channels[0].curves[2]->keys, source.animationLib.clips[0].layers[0].channels[0].curves[2]->keys );

	// Note: Between frames the keys are linear, so the pose is only close to the original
	EXPECT_LT( GetPoseDistance( loaded, source, 0 ), 1e-5f );
	EXPECT_LT( GetPoseDistance( loaded, source, 1 ), 1e-2f );
}

TEST( FbxFileExportTests, AClipWithoutKeysIsKept )
{
	ModelSource   source = MakeArm();
	AnimationClip empty;
	empty.name = "Clip";
	empty.stop = AnimationClip::kTicksPerSecond;
	empty.layers.push_back( AnimationClip::Layer{ "BaseLayer" } );
	source.animationLib.clips.push_back( empty );

	ScopedTempDir     directory;
	const ModelSource loaded = WriteAndRead( source, directory );
	ASSERT_EQ( loaded.animationLib.clips.size(), 2u );
	EXPECT_EQ( loaded.animationLib.clips[1].name, "Clip" );
	EXPECT_EQ( loaded.animationLib.clips[1].stop, empty.stop );
	ASSERT_EQ( loaded.animationLib.clips[1].layers.size(), 1u );
	EXPECT_TRUE( loaded.animationLib.clips[1].layers[0].channels.empty() );
}

TEST( FbxFileExportTests, TheMarksAndTheSpeedOfAClipComeBack )
{
	ModelSource source                       = MakeArm();
	source.animationLib.clips[0].marks       = { { "feetTogether", 1234567890123 }, { "feetTogether", 2 * AnimationClip::kTicksPerSecond }, { "sound", 0 } };
	source.animationLib.clips[0].groundSpeed = 1.4f;
	AnimationClip without                    = source.animationLib.clips[0];
	without.name                             = "without";
	without.marks                            = {};
	without.groundSpeed                      = 0.0f;
	source.animationLib.clips.push_back( without );

	ScopedTempDir     directory;
	const ModelSource loaded = WriteAndRead( source, directory );
	ASSERT_EQ( loaded.animationLib.clips.size(), 2u );
	for( int i = 0; i < 2; ++i )
	{
		EXPECT_EQ( loaded.animationLib.clips[i].marks, source.animationLib.clips[i].marks ) << i;
		EXPECT_EQ( loaded.animationLib.clips[i].groundSpeed, source.animationLib.clips[i].groundSpeed ) << i;
	}
}

TEST( FbxFileExportTests, TheRootMatrixBecomesAxesAndUnits )
{
	FbxDocument document = MakeSmallFbx();
	FbxNode&    settings = document.FindNode( "GlobalSettings" )->children[0];
	settings.children    = { MakeP( "UpAxis", "int", { FbxProperty::MakeInt32( 2 ) } ), MakeP( "FrontAxis", "int", { FbxProperty::MakeInt32( 1 ) } ), MakeP( "FrontAxisSign", "int", { FbxProperty::MakeInt32( -1 ) } ), MakeP( "UnitScaleFactor", "double", { FbxProperty::MakeDouble( 2.54 ) } ) };

	ScopedTempDir     directory;
	const ModelSource source = ImportDocument( document, directory );
	EXPECT_TRUE( IsClose( WriteAndRead( source, directory ).skeleton.rootMatrix, source.skeleton.rootMatrix, 1e-7f ) );

	// Note: A root matrix with a turn that isn't a swap of axes only keeps its axes and size
	ModelSource turned         = source;
	turned.skeleton.rootMatrix = GetMatrix44FromScaledTransform( ScaledTransform( Vec3::V_Zero, GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) ), Vec3::V_One ) );
	LogCapture log;
	EXPECT_TRUE( WriteAndRead( turned, directory ).skeleton.rootMatrix.IsInvertible() );
	EXPECT_TRUE( log.Contains( "warning: FbxFile: the root matrix isn't an axis swap and a scale" ) );
}

TEST( FbxFileExportTests, FrameRatesBecomeTimeModes )
{
	ScopedTempDir directory;
	for( const double rate : { 24.0, 30.0, 60.0, 23.976, 15.0 } )
	{
		ModelSource source            = MakeArm();
		source.animationLib.frameRate = rate;
		EXPECT_DOUBLE_EQ( WriteAndRead( source, directory ).animationLib.frameRate, rate );
	}
}

TEST( FbxFileExportTests, TexturesAreWrittenOnceAndAGlowTextureKeepsItsStrength )
{
	ModelSource  source = MakeArm();
	MaterialData glow;
	glow.name            = "Glow";
	glow.diffuseTexture  = "testSkin.png";
	glow.emissiveTexture = "testGlow.png";
	source.materials.push_back( glow );
	source.AddMesh( "Lamp", MakeTriangle( "Glow" ) );

	ScopedTempDir     directory;
	FbxDocument       document;
	const ModelSource loaded = WriteAndRead( source, directory, &document );
	EXPECT_EQ( CountObjects( document, "Texture" ), 3 );
	EXPECT_EQ( CountObjects( document, "Video" ), 3 );
	ASSERT_NE( loaded.FindMaterial( "Glow" ), nullptr );
	EXPECT_EQ( loaded.FindMaterial( "Glow" )->emissiveTexture, "testGlow.png" );
	EXPECT_TRUE( loaded.FindMaterial( "Glow" )->GetEmissiveColor() == Color::V_White );
}

TEST( FbxFileExportTests, AMaterialTheModelDoesntHaveIsWrittenByName )
{
	ModelSource source;
	source.AddMesh( "Wall", MakeTriangle( "LibraryStone" ) );

	ScopedTempDir     directory;
	const ModelSource loaded = WriteAndRead( source, directory );
	EXPECT_EQ( loaded.meshes[0].geometry.polygons[0].materialSlot, "LibraryStone" );
	ASSERT_NE( loaded.FindMaterial( "LibraryStone" ), nullptr );
	EXPECT_TRUE( loaded.FindMaterial( "LibraryStone" )->diffuseColor == Color::V_White );
}

TEST( FbxFileExportTests, PolygonsWithoutAMaterialGetNone )
{
	ModelSource source;
	source.AddMesh( "Plain", MakeTriangle( "" ) );

	ScopedTempDir     directory;
	FbxDocument       document;
	const ModelSource loaded = WriteAndRead( source, directory, &document );
	EXPECT_EQ( CountObjects( document, "Material" ), 0 );
	EXPECT_EQ( loaded.meshes[0].geometry.polygons[0].materialSlot, "" );
	EXPECT_TRUE( loaded.materials.empty() );
}

TEST( FbxFileExportTests, ASecondMeshOnABoneGetsAModelOfItsOwnUnderIt )
{
	ModelSource       source = MakeArm();
	ModelSource::Mesh second;
	second.name     = "Second";
	second.bone     = source.meshes[0].bone;
	second.geometry = MakeTriangle( "Flesh" );
	source.meshes.push_back( second );

	ScopedTempDir     directory;
	const ModelSource loaded = WriteAndRead( source, directory );
	ASSERT_EQ( loaded.meshes.size(), 2u );
	ASSERT_EQ( loaded.GetBoneCount(), source.GetBoneCount() + 1 );
	EXPECT_EQ( loaded.meshes[1].name, "Second" );
	EXPECT_EQ( loaded.skeleton.bones[loaded.meshes[1].bone].parent, source.meshes[0].bone );
	EXPECT_TRUE( IsClose( loaded.GetMeshMatrix( 1 ), source.GetMeshMatrix( 1 ), 1e-6f ) );
}
