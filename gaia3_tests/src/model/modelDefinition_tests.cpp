#include "testSkinning.h"

#include <core/model/formats/objFile.h>

#include <gtest/gtest.h>

TEST( ModelDefinitionTests, HasTheBoundsAndTrianglesOfTheModelAsBuilt )
{
	ModelSource source;
	ASSERT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/cube.obj", source ) );
	source.skeleton.bones[0].defaultTransform.position = Vec3( 0.0f, 5.0f, 0.0f );

	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data );
	EXPECT_EQ( definition.bounds.min, Vec3( -0.5f, 4.5f, -0.5f ) );
	EXPECT_EQ( definition.bounds.max, Vec3( 0.5f, 5.5f, 0.5f ) );
	EXPECT_EQ( definition.triangles.GetTriangleCount(), data.GetTriangleCount() );
	EXPECT_EQ( definition.triangles.GetPositions(), data.positions );

	// Note: Building again leaves nothing from the last model
	ModelSource().Build( definition, data );
	EXPECT_TRUE( definition.bounds.IsEmpty() );
	EXPECT_TRUE( definition.triangles.IsEmpty() );
}

TEST( ModelDefinitionTests, OnlyAPoseThatFitsMovesItsBounds )
{
	ModelSource source;
	ASSERT_TRUE( ObjFile::Import( GAIA3_ASSETS_PATH "models/cube.obj", source ) );
	ModelDefinition definition;
	ModelDrawData   data;
	source.Build( definition, data, nullptr, true );

	SkeletonPose pose      = definition.skeletonData.GetRestPose();
	pose.bones[0].position = Vec3( 3.0f, 0.0f, 0.0f );
	Skeleton skeleton;
	skeleton.SetData( definition.skeletonData );
	skeleton.SetPose( pose );
	MatrixPalette palette = BuildTestPalette( skeleton, definition.palette );
	ASSERT_TRUE( definition.Fits( palette ) );
	EXPECT_EQ( definition.GetPosedBounds( palette ).min, Vec3( 2.5f, -0.5f, -0.5f ) );

	palette.matrices.push_back( Matrix44() );
	EXPECT_FALSE( definition.Fits( palette ) );
	EXPECT_EQ( definition.GetPosedBounds( palette ).min, definition.bounds.min );
	EXPECT_EQ( definition.GetPosedBounds( MatrixPalette() ).min, definition.bounds.min );
}
