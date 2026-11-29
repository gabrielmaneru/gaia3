#include "testHelpers.h"

#include <gfx/model/fbxDocument.h>
#include <gfx/model/fbxFile.h>
#include <math/mathHelpers.h>

#include <algorithm>
#include <filesystem>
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

// Note: A square of two triangles in a model moved 1 along X and tipped by a pre-rotation, under a group turned a
// quarter around Y, in metres with Y up. The first triangle is stone, the second wood, and stone's colour is a texture
// in a folder of the machine that made the file. bConnectWood leaves wood out of the model's materials
FbxDocument MakeSmallFbx( bool bConnectWood = true )
{
	FbxDocument document;
	document.nodes.push_back( MakeNode( "GlobalSettings", {}, { MakeNode( "Properties70", {}, { MakeP( "UpAxis", "int", { FbxProperty::MakeInt32( 1 ) } ), MakeP( "UnitScaleFactor", "double", { FbxProperty::MakeDouble( 100.0 ) } ) } ) } ) );

	FbxNode modelType = MakeNode( "ObjectType", { FbxProperty::MakeString( "Model" ) },
	                              { MakeNode( "Count", { FbxProperty::MakeInt32( 2 ) } ), MakeNode( "PropertyTemplate", { FbxProperty::MakeString( "FbxNode" ) }, { MakeNode( "Properties70", {}, { MakeVectorP( "Lcl Scaling", 1, 1, 1 ) } ) } ) } );
	document.nodes.push_back( MakeNode( "Definitions", {},
	                                    { MakeNode( "Count", { FbxProperty::MakeInt32( 6 ) } ), modelType, MakeNode( "ObjectType", { FbxProperty::MakeString( "Geometry" ) }, { MakeNode( "Count", { FbxProperty::MakeInt32( 1 ) } ) } ),
	                                      MakeNode( "ObjectType", { FbxProperty::MakeString( "Material" ) }, { MakeNode( "Count", { FbxProperty::MakeInt32( 2 ) } ) } ),
	                                      MakeNode( "ObjectType", { FbxProperty::MakeString( "Texture" ) }, { MakeNode( "Count", { FbxProperty::MakeInt32( 1 ) } ) } ) } ) );

	FbxNode square = MakeNode( "Model", { FbxProperty::MakeInt64( 10 ), FbxProperty::MakeString( MakeName( "Square", "Model" ) ), FbxProperty::MakeString( "Mesh" ) },
	                           { MakeNode( "Properties70", {}, { MakeVectorP( "Lcl Translation", 1, 0, 0 ), MakeVectorP( "PreRotation", -90, 0, 0 ) } ) } );
	FbxNode group = MakeNode( "Model", { FbxProperty::MakeInt64( 11 ), FbxProperty::MakeString( MakeName( "Group", "Model" ) ), FbxProperty::MakeString( "Null" ) },
	                          { MakeNode( "Properties70", {}, { MakeVectorP( "Lcl Rotation", 0, 90, 0 ) } ) } );

	FbxNode normals = MakeNode( "LayerElementNormal", { FbxProperty::MakeInt32( 0 ) },
	                            { MakeNode( "MappingInformationType", { FbxProperty::MakeString( "ByPolygonVertex" ) } ), MakeNode( "ReferenceInformationType", { FbxProperty::MakeString( "Direct" ) } ),
	                              MakeNode( "Normals", { MakeDoubles( { 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1 } ) } ) } );
	FbxNode uvs = MakeNode( "LayerElementUV", { FbxProperty::MakeInt32( 0 ) },
	                        { MakeNode( "MappingInformationType", { FbxProperty::MakeString( "ByPolygonVertex" ) } ), MakeNode( "ReferenceInformationType", { FbxProperty::MakeString( "IndexToDirect" ) } ),
	                          MakeNode( "UV", { MakeDoubles( { 0, 0, 1, 0, 1, 1, 0, 1 } ) } ), MakeNode( "UVIndex", { MakeInts( { 0, 1, 2, 0, 2, 3 } ) } ) } );
	FbxNode materials = MakeNode( "LayerElementMaterial", { FbxProperty::MakeInt32( 0 ) },
	                              { MakeNode( "MappingInformationType", { FbxProperty::MakeString( "ByPolygon" ) } ), MakeNode( "ReferenceInformationType", { FbxProperty::MakeString( "IndexToDirect" ) } ),
	                                MakeNode( "Materials", { MakeInts( { 0, bConnectWood ? 1 : 0 } ) } ) } );
	FbxNode geometry = MakeNode( "Geometry", { FbxProperty::MakeInt64( 20 ), FbxProperty::MakeString( MakeName( "", "Geometry" ) ), FbxProperty::MakeString( "Mesh" ) },
	                             { MakeNode( "Vertices", { MakeDoubles( { 0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0 } ) } ), MakeNode( "PolygonVertexIndex", { MakeInts( { 0, 1, ~2, 0, 2, ~3 } ) } ),
	                               MakeNode( "Edges", { MakeInts( { 0, 1, 2, 5 } ) } ), normals, uvs, materials } );

	FbxNode stone = MakeNode( "Material", { FbxProperty::MakeInt64( 30 ), FbxProperty::MakeString( MakeName( "Stone", "Material" ) ), FbxProperty::MakeString( "" ) } );
	FbxNode wood  = MakeNode( "Material", { FbxProperty::MakeInt64( 31 ), FbxProperty::MakeString( MakeName( "Wood", "Material" ) ), FbxProperty::MakeString( "" ) },
	                          { MakeNode( "Properties70", {}, { MakeP( "DiffuseColor", "Color", { FbxProperty::MakeDouble( 0.5 ), FbxProperty::MakeDouble( 0.25 ), FbxProperty::MakeDouble( 0.0 ) } ) } ) } );
	FbxNode texture = MakeNode( "Texture", { FbxProperty::MakeInt64( 40 ), FbxProperty::MakeString( MakeName( "bricks", "Texture" ) ), FbxProperty::MakeString( "" ) },
	                            { MakeNode( "RelativeFilename", { FbxProperty::MakeString( "C:\\art\\bricks.png" ) } ) } );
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

// Note: The small file with a bone under the group, the square skinned to it, its corners at full, full, half and a
// quarter weight, a bind pose for the bone, and a one second clip moving the bone 2 along X with a linear curve
FbxDocument MakeSkinnedFbx()
{
	FbxDocument document = MakeSmallFbx();
	FbxNode&    objects  = *document.FindNode( "Objects" );
	FbxNode&    links    = *document.FindNode( "Connections" );

	objects.children.push_back( MakeNode( "Model", { FbxProperty::MakeInt64( 12 ), FbxProperty::MakeString( MakeName( "Bone", "Model" ) ), FbxProperty::MakeString( "LimbNode" ) } ) );
	objects.children.push_back( MakeNode( "Deformer", { FbxProperty::MakeInt64( 50 ), FbxProperty::MakeString( MakeName( "", "Deformer" ) ), FbxProperty::MakeString( "Skin" ) } ) );
	objects.children.push_back( MakeNode( "Deformer", { FbxProperty::MakeInt64( 51 ), FbxProperty::MakeString( MakeName( "", "SubDeformer" ) ), FbxProperty::MakeString( "Cluster" ) },
	                                      { MakeNode( "Indexes", { MakeInts( { 0, 1, 2, 3 } ) } ), MakeNode( "Weights", { MakeDoubles( { 1, 1, 0.5, 0.25 } ) } ),
	                                        MakeNode( "Transform", { MakeDoubles( MakeTranslationValues( 0, 0, 0 ) ) } ), MakeNode( "TransformLink", { MakeDoubles( MakeTranslationValues( 0, 3, 0 ) ) } ) } ) );
	objects.children.push_back( MakeNode( "Pose", { FbxProperty::MakeInt64( 60 ), FbxProperty::MakeString( MakeName( "BIND_POSES", "Pose" ) ), FbxProperty::MakeString( "BindPose" ) },
	                                      { MakeNode( "NbPoseNodes", { FbxProperty::MakeInt32( 1 ) } ),
	                                        MakeNode( "PoseNode", {}, { MakeNode( "Node", { FbxProperty::MakeInt64( 12 ) } ), MakeNode( "Matrix", { MakeDoubles( MakeTranslationValues( 0, 3, 0 ) ) } ) } ) } ) );

	FbxNode stopTime = MakeP( "LocalStop", "KTime", { FbxProperty::MakeInt64( AnimationClip::kTicksPerSecond ) } );
	objects.children.push_back( MakeNode( "AnimationStack", { FbxProperty::MakeInt64( 70 ), FbxProperty::MakeString( MakeName( "Fly", "AnimStack" ) ), FbxProperty::MakeString( "" ) },
	                                      { MakeNode( "Properties70", {}, { stopTime } ) } ) );
	objects.children.push_back( MakeNode( "AnimationLayer", { FbxProperty::MakeInt64( 71 ), FbxProperty::MakeString( MakeName( "BaseLayer", "AnimLayer" ) ), FbxProperty::MakeString( "" ) } ) );
	objects.children.push_back( MakeNode( "AnimationCurveNode", { FbxProperty::MakeInt64( 72 ), FbxProperty::MakeString( MakeName( "T", "AnimCurveNode" ) ), FbxProperty::MakeString( "" ) },
	                                      { MakeNode( "Properties70", {}, { MakeP( "d|X", "Number", { FbxProperty::MakeDouble( 0.0 ) } ), MakeP( "d|Y", "Number", { FbxProperty::MakeDouble( 3.0 ) } ),
	                                                                        MakeP( "d|Z", "Number", { FbxProperty::MakeDouble( 0.0 ) } ) } ) } ) );
	objects.children.push_back( MakeNode( "AnimationCurve", { FbxProperty::MakeInt64( 73 ), FbxProperty::MakeString( MakeName( "", "AnimCurve" ) ), FbxProperty::MakeString( "" ) },
	                                      { MakeNode( "Default", { FbxProperty::MakeDouble( 0.0 ) } ), MakeNode( "KeyTime", { MakeInt64s( { 0, AnimationClip::kTicksPerSecond } ) } ),
	                                        MakeNode( "KeyValueFloat", { MakeFloats( { 0.0f, 2.0f } ) } ), MakeNode( "KeyAttrFlags", { MakeInts( { 260 } ) } ),
	                                        MakeNode( "KeyAttrDataFloat", { MakeFloats( { 0.0f, 0.0f, 0.0f, 0.0f } ) } ), MakeNode( "KeyAttrRefCount", { MakeInts( { 2 } ) } ) } ) );

	// Note: Definitions count the third model, as a file the FBX SDK wrote would. Kinds it doesn't list aren't counted
	FbxNode& definitions = *document.FindNode( "Definitions" );
	definitions.FindChild( "Count" )->properties[0].integer = 7;
	definitions.children[1].FindChild( "Count" )->properties[0].integer = 3;

	for( FbxNode link : { MakeLink( "OO", 12, 11 ), MakeLink( "OO", 50, 20 ), MakeLink( "OO", 51, 50 ), MakeLink( "OO", 12, 51 ), MakeLink( "OO", 71, 70 ), MakeLink( "OO", 72, 71 ),
	                      MakeLink( "OP", 72, 12, "Lcl Translation" ), MakeLink( "OP", 73, 72, "d|X" ) } )
	{
		links.children.push_back( link );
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

FbxDocument ExportAndRead( const ModelAsset& asset, const ScopedTempDir& directory )
{
	const std::string path = directory.PathTo( "saved.fbx" );
	EXPECT_TRUE( FbxFile::Export( path, asset ) );

	FbxDocument document;
	EXPECT_TRUE( FbxDocument::Read( path, document ) );
	return document;
}

u32 FindNode( const ModelAsset& asset, const std::string& name )
{
	for( u32 i = 0; i < asset.nodes.size(); ++i )
	{
		if( asset.nodes[i].name == name )
			return i;
	}
	return ModelNode::kNoIndex;
}

Vec3 Apply( const Matrix44& matrix, const Vec3& point )
{
	return Vec3( matrix * Vec4( point, 1.0f ) );
}

const FbxNode* FindObject( const FbxDocument& document, i64 id )
{
	for( const FbxNode& object : document.FindNode( "Objects" )->children )
	{
		if( !object.properties.empty() && object.properties[0].integer == id )
			return &object;
	}
	return nullptr;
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
} // namespace

TEST( FbxFileTests, ModelsBecomeNodesUnderTheirParents )
{
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeSmallFbx(), directory );

	ASSERT_EQ( asset.nodes.size(), 2u );
	const u32 square = FindNode( asset, "Square" );
	const u32 group  = FindNode( asset, "Group" );
	ASSERT_NE( square, ModelNode::kNoIndex );
	EXPECT_EQ( asset.nodes[square].parent, group );
	EXPECT_EQ( asset.nodes[group].parent, ModelNode::kNoIndex );
	EXPECT_EQ( asset.nodes[group].geometry, ModelNode::kNoIndex );
	EXPECT_EQ( asset.nodes[square].sourceId, 10 );
	EXPECT_EQ( asset.nodes[square].sourceGeometryId, 20 );
	EXPECT_NE( asset.sourceDocument, nullptr );
}

TEST( FbxFileTests, TransformsFollowTheFbxFormula )
{
	// Note: Pre-rotation -90 around X takes up to back, the square's offset moves it 1 along X, and the group's quarter
	// turn around Y takes X to -Z and Z to X
	ScopedTempDir    directory;
	const ModelAsset asset  = ImportDocument( MakeSmallFbx(), directory );
	const u32        square = FindNode( asset, "Square" );

	EXPECT_TRUE( IsClose( Apply( asset.GetModelMatrix( square ), Vec3( 0.0f, 1.0f, 0.0f ) ), Vec3( -1.0f, 0.0f, -1.0f ), 1e-5f ) );
}

TEST( FbxFileTests, NodesKeepTheirTransformParts )
{
	// Note: The square's pre-rotation stays apart from its rotation, so animating the rotation keeps it
	ScopedTempDir    directory;
	const ModelAsset asset  = ImportDocument( MakeSmallFbx(), directory );
	const u32        square = FindNode( asset, "Square" );
	ASSERT_TRUE( asset.nodes[square].transformParts.has_value() );
	EXPECT_TRUE( IsClose( asset.nodes[square].transformParts->preRotation, Vec3( -90.0f, 0.0f, 0.0f ), 1e-6f ) );
	EXPECT_TRUE( IsClose( Apply( asset.nodes[square].transformParts->ToMatrix44(), Vec3::V_Zero ), asset.nodes[square].transform.position, 1e-5f ) );
}

TEST( FbxFileTests, AnimatedBonesMoveTheirVertices )
{
	// Note: The bone's X goes from 0 to 2 over the second, inside the group, which takes X to -Z
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeSkinnedFbx(), directory );
	ModelData        data;
	asset.BuildModelData( data );
	ASSERT_FALSE( data.skeleton.IsEmpty() );

	std::vector<Matrix44> start;
	std::vector<Matrix44> end;
	std::vector<Matrix44> matrices;
	data.skeleton.EvaluateNodes( &data.skeleton.clips[0], 0.0, matrices );
	data.skeleton.BuildPalette( matrices, start );
	data.skeleton.EvaluateNodes( &data.skeleton.clips[0], 1.0, matrices );
	data.skeleton.BuildPalette( matrices, end );

	const Vec3 moved = Vec3( asset.GetModelMatrix( FindNode( asset, "Group" ) ) * Vec4( 2.0f, 0.0f, 0.0f, 0.0f ) );
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		const u32  entry = data.boneIndices[vertex][0];
		const Vec3 from  = Apply( start[entry], data.positions[vertex] );
		const Vec3 to    = Apply( end[entry], data.positions[vertex] );
		EXPECT_FLOAT_EQ( data.boneWeights[vertex].x, 1.0f );
		EXPECT_TRUE( IsClose( to - from, moved, 1e-4f ) ) << vertex;
	}
}

TEST( FbxFileTests, MovedNodesAreSavedKeepingTheirPreRotation )
{
	// Note: The square moved and turned in its group, the group left alone
	ScopedTempDir directory;
	ModelAsset    asset  = ImportDocument( MakeSmallFbx(), directory );
	const u32     square = FindNode( asset, "Square" );
	const Transform moved( Vec3( 3.0f, 4.0f, 5.0f ), Transform::FromMatrix44( TransformParts::MakeEulerRotation( Vec3( 0.0f, 45.0f, 0.0f ), 0 ) ).rotation, Vec3::V_One );
	asset.nodes[square].SetTransform( moved );

	const FbxDocument saved = ExportAndRead( asset, directory );
	ModelAsset        loaded;
	ASSERT_TRUE( FbxFile::Import( directory.PathTo( "saved.fbx" ), loaded ) );
	const ModelNode& node = loaded.nodes[FindNode( loaded, "Square" )];
	EXPECT_TRUE( IsClose( node.transform.position, moved.position, 1e-4f ) );
	EXPECT_TRUE( IsClose( Apply( node.transform.ToMatrix44(), Vec3( 1.0f, 0.0f, 0.0f ) ), Apply( moved.ToMatrix44(), Vec3( 1.0f, 0.0f, 0.0f ) ), 1e-4f ) );
	EXPECT_TRUE( IsClose( node.transformParts->preRotation, Vec3( -90.0f, 0.0f, 0.0f ), 1e-6f ) );

	// Note: The group's own values, and the parts nothing changed, are written as the file had them
	const FbxDocument original = MakeSmallFbx();
	EXPECT_TRUE( *FindObject( saved, 11 ) == *FindObject( original, 11 ) );
}

TEST( FbxFileTests, AddedBonesAreSavedAsBonesInTheBindPose )
{
	// Note: A bone added under the skinned file's bone, bound where it is
	ScopedTempDir directory;
	ModelAsset    asset = ImportDocument( MakeSkinnedFbx(), directory );
	ModelNode     tip;
	tip.name               = "Tip";
	tip.type               = "LimbNode";
	tip.parent             = FindNode( asset, "Bone" );
	tip.transform.position = Vec3( 0.0f, 2.0f, 0.0f );
	tip.bindPose           = asset.fileToModel.Inverse() * asset.GetModelMatrix( tip.parent ) * tip.transform.ToMatrix44();
	asset.nodes.push_back( tip );

	const FbxDocument saved = ExportAndRead( asset, directory );
	EXPECT_EQ( CountObjects( saved, "NodeAttribute" ), CountObjects( MakeSkinnedFbx(), "NodeAttribute" ) + 1 );
	EXPECT_EQ( FindObject( saved, 60 )->FindChild( "NbPoseNodes" )->properties[0].integer, 2 );

	ModelAsset loaded;
	ASSERT_TRUE( FbxFile::Import( directory.PathTo( "saved.fbx" ), loaded ) );
	const u32 loadedTip = FindNode( loaded, "Tip" );
	ASSERT_NE( loadedTip, ModelNode::kNoIndex );
	EXPECT_TRUE( loaded.nodes[loadedTip].IsBone() );
	EXPECT_EQ( loaded.nodes[loadedTip].parent, FindNode( loaded, "Bone" ) );
	ASSERT_TRUE( loaded.nodes[loadedTip].bindPose.has_value() );
	EXPECT_TRUE( IsClose( Vec3( loaded.nodes[loadedTip].bindPose->col[3] ), Vec3( tip.bindPose->col[3] ), 1e-5f ) );
}

TEST( FbxFileTests, NewChannelsAndCurvesAreAddedToTheirLayer )
{
	// Note: The square's rotation keyed around Z, a channel the file doesn't have, and a Y curve added to the bone's
	ScopedTempDir directory;
	ModelAsset    asset  = ImportDocument( MakeSkinnedFbx(), directory );
	const u32     square = FindNode( asset, "Square" );
	AnimationChannel rotation;
	rotation.node      = square;
	rotation.property  = "Lcl Rotation";
	rotation.curves[2] = AnimationCurve{ 0.0f, { AnimationKey{ 0, 0.0f, 0x108 }, AnimationKey{ AnimationClip::kTicksPerSecond, 90.0f, 0x108 } } };
	asset.clips[0].layers[0].channels.push_back( rotation );
	asset.clips[0].layers[0].channels[0].curves[1] = AnimationCurve{ 3.0f, { AnimationKey{ 0, 3.0f, 0x104 }, AnimationKey{ AnimationClip::kTicksPerSecond, 5.0f, 0x104 } } };

	const FbxDocument saved = ExportAndRead( asset, directory );
	EXPECT_EQ( CountObjects( saved, "AnimationCurveNode" ), 2 );
	EXPECT_EQ( CountObjects( saved, "AnimationCurve" ), 3 );

	ModelAsset loaded;
	ASSERT_TRUE( FbxFile::Import( directory.PathTo( "saved.fbx" ), loaded ) );
	const std::vector<AnimationChannel>& channels = loaded.clips[0].layers[0].channels;
	ASSERT_EQ( channels.size(), 2u );
	const auto rotationIt = std::find_if( channels.begin(), channels.end(), []( const AnimationChannel& channel ) { return channel.property == "Lcl Rotation"; } );
	ASSERT_NE( rotationIt, channels.end() );
	EXPECT_EQ( rotationIt->node, FindNode( loaded, "Square" ) );
	ASSERT_TRUE( rotationIt->curves[2].has_value() );
	EXPECT_EQ( rotationIt->curves[2]->keys.size(), 2u );
	EXPECT_FLOAT_EQ( rotationIt->curves[2]->keys[1].value, 90.0f );
	EXPECT_EQ( rotationIt->curves[2]->keys[1].flags, 0x108 );
	EXPECT_FALSE( rotationIt->curves[0].has_value() );

	const auto translationIt = std::find_if( channels.begin(), channels.end(), []( const AnimationChannel& channel ) { return channel.property == "Lcl Translation"; } );
	ASSERT_TRUE( translationIt->curves[1].has_value() );
	EXPECT_FLOAT_EQ( translationIt->curves[1]->keys[1].value, 5.0f );
}

TEST( FbxFileTests, GeometryKeepsItsCornersNormalsUVsAndMaterials )
{
	ScopedTempDir      directory;
	const ModelAsset   asset = ImportDocument( MakeSmallFbx(), directory );
	const PolygonMesh& mesh  = asset.geometries[asset.nodes[FindNode( asset, "Square" )].geometry];

	ASSERT_EQ( mesh.positions.size(), 4u );
	ASSERT_EQ( mesh.polygons.size(), 2u );
	EXPECT_EQ( mesh.polygons[1].firstCorner, 3u );
	EXPECT_EQ( mesh.corners[5].position, 3u );
	EXPECT_EQ( mesh.corners[5].uv, 3u );
	EXPECT_EQ( mesh.corners[5].normal, 5u );
	EXPECT_TRUE( mesh.uvs[2] == Vec2( 1.0f, 1.0f ) );
	EXPECT_EQ( mesh.polygons[0].materialSlot, "Stone" );
	EXPECT_EQ( mesh.polygons[1].materialSlot, "Wood" );
}

TEST( FbxFileTests, MaterialsTakeTheirColoursAndTextures )
{
	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( MakeSmallFbx(), directory );

	ASSERT_EQ( asset.materials.size(), 2u );
	const MaterialData* stone = asset.FindMaterial( "Stone" );
	const MaterialData* wood  = asset.FindMaterial( "Wood" );
	ASSERT_NE( stone, nullptr );
	ASSERT_NE( wood, nullptr );

	// Note: The texture is found by its file name wherever the project has it, and replaces the colour
	EXPECT_EQ( stone->diffuseTexture, "bricks.png" );
	EXPECT_TRUE( stone->diffuseColor == Color::V_White );
	EXPECT_TRUE( wood->diffuseColor == Color( 0.5f, 0.25f, 0.0f ) );
	EXPECT_TRUE( wood->GetEmissiveColor() == Color::V_Black );
}

TEST( FbxFileTests, AxesAndUnitsBecomeTheEngines )
{
	// Note: Z up in centimetres, as 3ds Max writes, 100 up the file's Z is a metre up the engine's Y
	FbxDocument document = MakeSmallFbx();
	FbxNode&    settings = document.FindNode( "GlobalSettings" )->children[0];
	settings.children    = { MakeP( "UpAxis", "int", { FbxProperty::MakeInt32( 2 ) } ), MakeP( "FrontAxis", "int", { FbxProperty::MakeInt32( 1 ) } ),
		                     MakeP( "FrontAxisSign", "int", { FbxProperty::MakeInt32( -1 ) } ), MakeP( "UnitScaleFactor", "double", { FbxProperty::MakeDouble( 1.0 ) } ) };

	ScopedTempDir    directory;
	const ModelAsset asset = ImportDocument( document, directory );

	EXPECT_TRUE( IsClose( Apply( asset.fileToModel, Vec3( 0.0f, 0.0f, 100.0f ) ), Vec3( 0.0f, 1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Apply( asset.fileToModel, Vec3( 0.0f, 100.0f, 0.0f ) ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( Apply( asset.fileToModel, Vec3( 100.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( FbxFileTests, SavingAnUnchangedModelKeepsTheFile )
{
	ScopedTempDir     directory;
	const FbxDocument original = MakeSmallFbx();
	const ModelAsset  asset    = ImportDocument( original, directory );

	EXPECT_TRUE( ExportAndRead( asset, directory ) == original );
}

TEST( FbxFileTests, AMovedVertexIsWrittenAndTheRestKept )
{
	ScopedTempDir     directory;
	const FbxDocument original = MakeSmallFbx();
	ModelAsset        asset    = ImportDocument( original, directory );
	asset.geometries[0].positions[2] = Vec3( 2.0f, 2.0f, 0.5f );

	const FbxDocument saved    = ExportAndRead( asset, directory );
	const FbxNode*    geometry = FindObject( saved, 20 );
	ASSERT_NE( geometry, nullptr );
	EXPECT_EQ( geometry->FindChild( "Vertices" )->properties[0].doubles[8], 0.5 );
	EXPECT_TRUE( *geometry->FindChild( "LayerElementUV" ) == *FindObject( original, 20 )->FindChild( "LayerElementUV" ) );
	EXPECT_TRUE( *saved.FindNode( "Connections" ) == *original.FindNode( "Connections" ) );
}

TEST( FbxFileTests, AMaterialTheModelDidntUseIsConnected )
{
	// Note: Wood is in the file but not the model's, using it connects it and points the polygon at it
	ScopedTempDir directory;
	ModelAsset    asset                         = ImportDocument( MakeSmallFbx( false ), directory );
	asset.geometries[0].polygons[1].materialSlot = "Wood";

	const std::string path = directory.PathTo( "saved.fbx" );
	ASSERT_TRUE( FbxFile::Export( path, asset ) );
	ModelAsset loaded;
	ASSERT_TRUE( FbxFile::Import( path, loaded ) );

	EXPECT_EQ( loaded.geometries[0].polygons[0].materialSlot, "Stone" );
	EXPECT_EQ( loaded.geometries[0].polygons[1].materialSlot, "Wood" );
}

TEST( FbxFileTests, RemovedNodesLeaveTheFileAndTheirChildrenMoveUp )
{
	ScopedTempDir directory;
	ModelAsset    asset  = ImportDocument( MakeSmallFbx(), directory );
	const u32     square = FindNode( asset, "Square" );
	const u32     group  = FindNode( asset, "Group" );

	// Note: As the Model Editor deletes a node, the child takes over its parent's place
	asset.nodes[square].parent    = ModelNode::kNoIndex;
	asset.nodes[square].transform = asset.nodes[group].transform * asset.nodes[square].transform;
	asset.nodes.erase( asset.nodes.begin() + group );

	const FbxDocument saved = ExportAndRead( asset, directory );
	EXPECT_EQ( FindObject( saved, 11 ), nullptr );
	EXPECT_EQ( CountObjects( saved, "Model" ), 1 );
	EXPECT_EQ( GetDefinitionCount( saved, "Model" ), 1 );

	bool bSquareAtRoot = false;
	for( const FbxNode& link : saved.FindNode( "Connections" )->children )
	{
		EXPECT_NE( link.properties[2].integer, 11 );
		bSquareAtRoot = bSquareAtRoot || ( link.properties[1].integer == 10 && link.properties[2].integer == 0 );
	}
	EXPECT_TRUE( bSquareAtRoot );
}

TEST( FbxFileTests, NewNodesAreAddedWithTheirGeometry )
{
	// Note: Like splitting a sub-mesh off, a new node with its own geometry, placed where the square is
	ScopedTempDir directory;
	ModelAsset    asset  = ImportDocument( MakeSmallFbx(), directory );
	const u32     square = FindNode( asset, "Square" );

	PolygonMesh wood = asset.geometries[0];
	wood.polygons.erase( wood.polygons.begin() );
	const u32 added                 = asset.AddNode( "Square_Wood", wood, asset.nodes[square].parent );
	asset.nodes[added].transform    = asset.nodes[square].transform;
	asset.geometries[0].polygons.pop_back();
	const Vec3 corner = Apply( asset.GetModelMatrix( added ), asset.geometries[1].positions[3] );

	const std::string path = directory.PathTo( "saved.fbx" );
	ASSERT_TRUE( FbxFile::Export( path, asset ) );
	ModelAsset loaded;
	ASSERT_TRUE( FbxFile::Import( path, loaded ) );

	const u32 loadedAdded = FindNode( loaded, "Square_Wood" );
	ASSERT_NE( loadedAdded, ModelNode::kNoIndex );
	EXPECT_EQ( loaded.nodes[loadedAdded].parent, FindNode( loaded, "Group" ) );
	const PolygonMesh& loadedWood = loaded.geometries[loaded.nodes[loadedAdded].geometry];
	ASSERT_EQ( loadedWood.polygons.size(), 1u );
	EXPECT_EQ( loadedWood.polygons[0].materialSlot, "Wood" );
	EXPECT_TRUE( IsClose( Apply( loaded.GetModelMatrix( loadedAdded ), loadedWood.positions[3] ), corner, 1e-5f ) );
	EXPECT_EQ( loaded.geometries[loaded.nodes[FindNode( loaded, "Square" )].geometry].polygons.size(), 1u );

	FbxDocument saved;
	ASSERT_TRUE( FbxDocument::Read( path, saved ) );
	EXPECT_EQ( GetDefinitionCount( saved, "Model" ), 3 );
	EXPECT_EQ( GetDefinitionCount( saved, "Geometry" ), 2 );
}

TEST( FbxFileTests, EditedMaterialColoursAreSaved )
{
	ScopedTempDir     directory;
	const FbxDocument original = MakeSmallFbx();
	ModelAsset        asset    = ImportDocument( original, directory );
	for( MaterialData& material : asset.materials )
	{
		if( material.name == "Wood" )
		{
			material.diffuseColor  = Color( 0.0f, 1.0f, 0.0f );
			material.emissiveColor = Color( 2.0f, 0.0f, 0.0f );
			material.shininess     = 20.0f;
		}
	}

	const std::string path = directory.PathTo( "saved.fbx" );
	ASSERT_TRUE( FbxFile::Export( path, asset ) );
	ModelAsset loaded;
	ASSERT_TRUE( FbxFile::Import( path, loaded ) );

	const MaterialData* wood = loaded.FindMaterial( "Wood" );
	ASSERT_NE( wood, nullptr );
	EXPECT_TRUE( wood->diffuseColor == Color( 0.0f, 1.0f, 0.0f ) );
	EXPECT_TRUE( wood->GetEmissiveColor() == Color( 2.0f, 0.0f, 0.0f ) );
	EXPECT_FLOAT_EQ( wood->shininess, 20.0f );

	// Note: The material that didn't change is left exactly as it was
	FbxDocument saved;
	ASSERT_TRUE( FbxDocument::Read( path, saved ) );
	EXPECT_TRUE( *FindObject( saved, 30 ) == *FindObject( original, 30 ) );
}

TEST( FbxFileTests, SwappedTexturesAreConnected )
{
	// Note: Stone gets a texture the file doesn't have, added with its video. Wood glows with the texture stone had,
	// which is reused
	ScopedTempDir directory;
	ModelAsset    asset = ImportDocument( MakeSmallFbx(), directory );
	for( MaterialData& material : asset.materials )
	{
		if( material.name == "Stone" )
		{
			material.diffuseTexture = "props/textures/marble.png";
		}
		if( material.name == "Wood" )
		{
			material.emissiveTexture = "bricks.png";
		}
	}

	const std::string path = directory.PathTo( "saved.fbx" );
	ASSERT_TRUE( FbxFile::Export( path, asset ) );
	ModelAsset loaded;
	ASSERT_TRUE( FbxFile::Import( path, loaded ) );

	EXPECT_EQ( loaded.FindMaterial( "Stone" )->diffuseTexture, "marble.png" );
	EXPECT_EQ( loaded.FindMaterial( "Wood" )->emissiveTexture, "bricks.png" );
	EXPECT_TRUE( loaded.FindMaterial( "Wood" )->GetEmissiveColor() == Color::V_White );

	FbxDocument saved;
	ASSERT_TRUE( FbxDocument::Read( path, saved ) );
	EXPECT_EQ( CountObjects( saved, "Texture" ), 2 );
	EXPECT_EQ( CountObjects( saved, "Video" ), 1 );
	EXPECT_EQ( GetDefinitionCount( saved, "Texture" ), 2 );
}

TEST( FbxFileTests, OnlyModelsFromFbxFilesCanBeSavedAsFbx )
{
	ScopedTempDir directory;
	ModelAsset    asset;
	PolygonMesh   triangle;
	triangle.positions = { Vec3::V_Zero, Vec3( 1.0f, 0.0f, 0.0f ), Vec3( 0.0f, 1.0f, 0.0f ) };
	triangle.corners   = { PolygonCorner{ 0 }, PolygonCorner{ 1 }, PolygonCorner{ 2 } };
	triangle.polygons  = { Polygon{ 0, 3, "" } };
	asset.AddNode( "triangle", triangle );

	EXPECT_FALSE( FbxFile::Export( directory.PathTo( "triangle.fbx" ), asset ) );
}

TEST( FbxFileTests, ThePhoenixReadsAndSavesUnchanged )
{
	const std::string path = std::string( GAIA3_SAMPLE_ASSETS_PATH ) + "phoenix-bird/source/fly.fbx";
	if( !std::filesystem::exists( path ) )
	{
		GTEST_SKIP() << "The phoenix sample isn't here";
	}

	ModelAsset asset;
	ASSERT_TRUE( FbxFile::Import( path, asset ) );

	// Note: 88 bones and one mesh of two materials, in a file of 0.1 cm units with Y up
	EXPECT_EQ( asset.nodes.size(), 89u );
	ASSERT_EQ( asset.geometries.size(), 1u );
	EXPECT_EQ( asset.geometries[0].positions.size(), 3484u );
	EXPECT_EQ( asset.geometries[0].polygons.size(), 2267u );
	ASSERT_EQ( asset.materials.size(), 2u );
	EXPECT_EQ( asset.materials[0].diffuseTexture, "Tex_Ride_FengHuang_01a_D_A.tga" );
	EXPECT_FALSE( asset.materials[0].opacityTexture.empty() );
	EXPECT_TRUE( IsClose( Apply( asset.fileToModel, Vec3( 1000.0f, 0.0f, 0.0f ) ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );

	ScopedTempDir directory;
	EXPECT_TRUE( ExportAndRead( asset, directory ) == *asset.sourceDocument );

	// Note: Its glow texture is on the specular colour, moving it to emissive reuses the file's texture and keeps the
	// specular link, which the engine doesn't read
	asset.materials[0].emissiveTexture = "phoenix-bird/textures/Tex_Ride_FengHuang_01a_E.tga";
	const std::string saved            = directory.PathTo( "glowing.fbx" );
	ASSERT_TRUE( FbxFile::Export( saved, asset ) );
	ModelAsset glowing;
	ASSERT_TRUE( FbxFile::Import( saved, glowing ) );
	EXPECT_EQ( glowing.materials[0].emissiveTexture, "Tex_Ride_FengHuang_01a_E.tga" );
	EXPECT_TRUE( glowing.materials[0].GetEmissiveColor() == Color::V_White );
	EXPECT_EQ( CountObjects( *glowing.sourceDocument, "Texture" ), CountObjects( *asset.sourceDocument, "Texture" ) );
}

TEST( FbxFileTests, SkinsBindPosesAndAnimationsAreRead )
{
	ScopedTempDir    directory;
	const ModelAsset asset  = ImportDocument( MakeSkinnedFbx(), directory );
	const u32        bone   = FindNode( asset, "Bone" );
	const u32        square = FindNode( asset, "Square" );
	ASSERT_NE( bone, ModelNode::kNoIndex );
	EXPECT_TRUE( asset.nodes[bone].IsBone() );
	EXPECT_EQ( asset.nodes[square].type, "Mesh" );

	ASSERT_EQ( asset.skins.size(), 1u );
	const ModelSkin& skin = asset.skins[0];
	EXPECT_EQ( skin.geometry, asset.nodes[square].geometry );
	ASSERT_EQ( skin.bones.size(), 1u );
	EXPECT_EQ( skin.bones[0].node, bone );
	EXPECT_TRUE( IsClose( Vec3( skin.bones[0].boneBindMatrix.col[3] ), Vec3( 0.0f, 3.0f, 0.0f ), 1e-6f ) );

	const PolygonMesh& mesh = asset.geometries[skin.geometry];
	ASSERT_EQ( mesh.weights.size(), 4u );
	EXPECT_FLOAT_EQ( mesh.weights[3][0].weight, 0.25f );
	ASSERT_TRUE( asset.nodes[bone].bindPose.has_value() );
	EXPECT_FALSE( asset.nodes[square].bindPose.has_value() );

	ASSERT_EQ( asset.clips.size(), 1u );
	const AnimationClip& clip = asset.clips[0];
	EXPECT_EQ( clip.name, "Fly" );
	EXPECT_DOUBLE_EQ( clip.GetLength(), 1.0 );
	ASSERT_EQ( clip.layers.size(), 1u );
	ASSERT_EQ( clip.layers[0].channels.size(), 1u );
	const AnimationChannel& channel = clip.layers[0].channels[0];
	EXPECT_EQ( channel.node, bone );
	EXPECT_EQ( channel.property, "Lcl Translation" );
	EXPECT_FLOAT_EQ( channel.defaultValue.y, 3.0f );
	ASSERT_TRUE( channel.curves[0].has_value() );
	EXPECT_FALSE( channel.curves[1].has_value() );
	ASSERT_EQ( channel.curves[0]->keys.size(), 2u );
	EXPECT_EQ( channel.curves[0]->keys[1].time, AnimationClip::kTicksPerSecond );
	EXPECT_FLOAT_EQ( channel.curves[0]->keys[1].value, 2.0f );
	EXPECT_EQ( channel.curves[0]->keys[1].flags, 260 );
}

TEST( FbxFileTests, SavingKeepsSkinsAndAnimationsExactly )
{
	ScopedTempDir     directory;
	const FbxDocument original = MakeSkinnedFbx();
	EXPECT_TRUE( ExportAndRead( ImportDocument( original, directory ), directory ) == original );
}

TEST( FbxFileTests, EditedWeightsBindsAndKeysAreSaved )
{
	ScopedTempDir directory;
	ModelAsset    asset  = ImportDocument( MakeSkinnedFbx(), directory );
	PolygonMesh&  mesh   = asset.geometries[asset.skins[0].geometry];
	mesh.weights[1]      = {};
	mesh.weights[2][0].weight = 0.75f;
	asset.skins[0].bones[0].boneBindMatrix.col[3] = Vec4( 0.0f, 4.0f, 0.0f, 1.0f );
	AnimationCurve& curve = *asset.clips[0].layers[0].channels[0].curves[0];
	curve.keys[1].value   = 5.0f;
	curve.keys.push_back( AnimationKey{ AnimationClip::kTicksPerSecond * 2, 1.0f, 8456, { 1.0f, 0.0f, 0.0f, 0.0f } } );
	asset.clips[0].stop = AnimationClip::kTicksPerSecond * 2;

	const std::string path = directory.PathTo( "saved.fbx" );
	ASSERT_TRUE( FbxFile::Export( path, asset ) );
	ModelAsset loaded;
	ASSERT_TRUE( FbxFile::Import( path, loaded ) );

	const PolygonMesh& loadedMesh = loaded.geometries[loaded.skins[0].geometry];
	EXPECT_TRUE( loadedMesh.weights[1].empty() );
	EXPECT_FLOAT_EQ( loadedMesh.weights[2][0].weight, 0.75f );
	EXPECT_FLOAT_EQ( loaded.skins[0].bones[0].boneBindMatrix.col[3].y, 4.0f );
	EXPECT_DOUBLE_EQ( loaded.clips[0].GetLength(), 2.0 );
	const AnimationCurve& loadedCurve = *loaded.clips[0].layers[0].channels[0].curves[0];
	ASSERT_EQ( loadedCurve.keys.size(), 3u );
	EXPECT_FLOAT_EQ( loadedCurve.keys[1].value, 5.0f );
	EXPECT_EQ( loadedCurve.keys[1].flags, 260 );
	EXPECT_EQ( loadedCurve.keys[2].flags, 8456 );
	EXPECT_FLOAT_EQ( loadedCurve.keys[2].data[0], 1.0f );
}

TEST( FbxFileTests, RemovingTheSkinnedMeshTakesItsSkinAndRemovingTheBoneItsCurves )
{
	ScopedTempDir directory;
	ModelAsset    asset  = ImportDocument( MakeSkinnedFbx(), directory );
	const u32     square = FindNode( asset, "Square" );
	const u32     bone   = FindNode( asset, "Bone" );

	// Note: As the Model Editor deletes nodes, the square with its geometry and skin, the bone with its channel
	asset.geometries.clear();
	asset.skins.clear();
	asset.clips[0].layers[0].channels.clear();
	asset.nodes.erase( asset.nodes.begin() + std::max( square, bone ) );
	asset.nodes.erase( asset.nodes.begin() + std::min( square, bone ) );
	for( ModelNode& node : asset.nodes )
	{
		node.geometry = ModelNode::kNoIndex;
	}

	const FbxDocument saved = ExportAndRead( asset, directory );
	EXPECT_EQ( CountObjects( saved, "Deformer" ), 0 );
	EXPECT_EQ( CountObjects( saved, "AnimationCurveNode" ), 0 );
	EXPECT_EQ( CountObjects( saved, "AnimationCurve" ), 0 );
	EXPECT_EQ( CountObjects( saved, "AnimationStack" ), 1 );
	EXPECT_EQ( FindObject( saved, 60 )->FindChild( "PoseNode" ), nullptr );
	EXPECT_EQ( FindObject( saved, 60 )->FindChild( "NbPoseNodes" )->properties[0].integer, 0 );
}

TEST( FbxFileTests, ThePhoenixHasItsSkinAndFlight )
{
	const std::string path = std::string( GAIA3_SAMPLE_ASSETS_PATH ) + "phoenix-bird/source/fly.fbx";
	if( !std::filesystem::exists( path ) )
	{
		GTEST_SKIP() << "The phoenix sample isn't here";
	}

	ModelAsset asset;
	ASSERT_TRUE( FbxFile::Import( path, asset ) );

	// Note: One skin on its 88 bones, every vertex fully weighted, and one clip of 101 keys at 30 frames a second
	ASSERT_EQ( asset.skins.size(), 1u );
	EXPECT_EQ( asset.skins[0].bones.size(), 88u );
	const PolygonMesh& mesh = asset.geometries[asset.skins[0].geometry];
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

	u64 bones = 0;
	for( const ModelNode& node : asset.nodes )
	{
		bones += node.IsBone() ? 1 : 0;
		EXPECT_TRUE( node.bindPose.has_value() ) << node.name;
	}
	EXPECT_EQ( bones, 88u );

	ASSERT_EQ( asset.clips.size(), 1u );
	EXPECT_EQ( asset.clips[0].name, "Take 001" );
	EXPECT_DOUBLE_EQ( asset.frameRate, 30.0 );
	EXPECT_NEAR( asset.clips[0].GetLength(), 3.333, 1e-3 );
	ASSERT_FALSE( asset.clips[0].layers.empty() );
	EXPECT_GT( asset.clips[0].layers[0].channels.size(), 88u );
	const std::optional<AnimationCurve>& curve = asset.clips[0].layers[0].channels[0].curves[0];
	ASSERT_TRUE( curve.has_value() );
	EXPECT_EQ( curve->keys.size(), 101u );
}
TEST( FbxFileTests, ThePhoenixFlies )
{
	const std::string path = std::string( GAIA3_SAMPLE_ASSETS_PATH ) + "phoenix-bird/source/fly.fbx";
	if( !std::filesystem::exists( path ) )
	{
		GTEST_SKIP() << "The phoenix sample isn't here";
	}

	ModelAsset asset;
	ASSERT_TRUE( FbxFile::Import( path, asset ) );
	ModelData data;
	asset.BuildModelData( data );

	// Note: The mesh's own entry and one per bone
	ASSERT_EQ( data.skeleton.palette.size(), 89u );
	ASSERT_EQ( data.boneIndices.size(), data.positions.size() );

	// Note: A tenth in, the wings are somewhere else than at the start, and nothing flew off. The clip flaps four times,
	// so a quarter in is where it started
	std::vector<Matrix44> matrices;
	std::vector<Matrix44> start;
	std::vector<Matrix44> later;
	data.skeleton.EvaluateNodes( &data.skeleton.clips[0], 0.0, matrices );
	data.skeleton.BuildPalette( matrices, start );
	data.skeleton.EvaluateNodes( &data.skeleton.clips[0], data.skeleton.clips[0].GetLength() * 0.1, matrices );
	data.skeleton.BuildPalette( matrices, later );

	const AABB bounds = data.GetBoundingVolume();
	float      moved  = 0.0f;
	for( u64 vertex = 0; vertex < data.positions.size(); ++vertex )
	{
		const u32  entry = data.boneIndices[vertex][0];
		const Vec3 from  = Apply( start[entry], data.positions[vertex] );
		const Vec3 to    = Apply( later[entry], data.positions[vertex] );
		moved            = std::max( moved, sqrtf( ( to - from ).LengthSq() ) );
		ASSERT_LT( sqrtf( ( to - bounds.GetCenter() ).LengthSq() ), bounds.GetRadius() * 4.0f ) << vertex;
	}
	EXPECT_GT( moved, bounds.GetRadius() * 0.05f );
}