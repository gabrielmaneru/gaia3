#include "gmodelFile.h"
#include "modelOperations.h"
#include "polygonPrimitives.h"
#include "testAsserts.h"

#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/system/resourceManager.h>

#include <gtest/gtest.h>

#include <filesystem>
#include <string>

namespace
{
std::string GetTestPath( const char* name )
{
	return ( std::filesystem::temp_directory_path() / name ).string();
}
} // namespace

TEST( GModelFileTests, ASavedModelLoadsBackWithWhatOnlyTheEditorKeeps )
{
	EditableModelSource saved;
	for( const PrimitiveShape shape : { PrimitiveShape::Cube, PrimitiveShape::Cylinder } )
	{
		PrimitiveParameters parameters = PrimitiveParameters::Make( shape );
		parameters.radius              = 0.3f;
		parameters.size                = Vec3( 1.0f, 2.0f, 3.0f );
		parameters.topScale            = Vec2( 0.5f, 0.75f );
		saved.AddMesh( PolygonPrimitives::GetName( shape ), PolygonPrimitives::Make( parameters ), MakeTranslation( Vec3( 1.0f, 2.0f, 3.0f ) ), parameters );
	}
	saved.meshStates[1].bHidden = true;
	ASSERT_TRUE( ModelOperations::SetMaterialSlot( saved.meshes[0].geometry, 0, "metal" ) );

	// Note: An FBX file alone would lose the roughness, the metallic and the two sides
	MaterialData metal;
	metal.name      = "metal";
	metal.roughness = 0.25f;
	metal.metallic  = 1.0f;
	metal.bTwoSided = true;
	saved.materials.push_back( metal );
	saved.materialLibraries.push_back( "testProps.mtl" );
	saved.bones[1].Editor_bDeform = false;

	ColliderShape shape;
	shape.Editor_settings.maxCorners = 12;
	shape.Editor_settings.cuts       = { ColliderCut{ 3, 0.1f } };
	shape.Editor_settings.meshes     = { "Cube" };
	shape.hull                       = ConvexHull( saved.meshes[0].geometry.positions );
	saved.collider.bodies.resize( 2 );
	saved.collider.bodies[0].shapes.push_back( shape );

	shape.Editor_settings.planes = { Plane( Vec3::V_Up, 0.25f ) };
	shape.density                = 3.0f;
	saved.collider.bodies[1].shapes.push_back( shape );
	saved.collider.bodies[1].bone             = 1;
	saved.collider.bodies[1].Editor_boneLabel = "Cylinder";
	saved.collider.joints.emplace_back().cone = 0.5f;

	const std::string path = GetTestPath( "gmodelFile_tests.gmodel" );
	ASSERT_TRUE( GModelFile::Save( path, saved ) );

	EditableModelSource loaded;
	ASSERT_TRUE( GModelFile::Load( path, loaded ) );
	std::filesystem::remove( path );

	ASSERT_EQ( loaded.meshes.size(), 2u );
	ASSERT_EQ( loaded.meshStates.size(), 2u );
	EXPECT_EQ( loaded.meshes[0].name, "Cube" );
	EXPECT_EQ( loaded.meshes[0].geometry.positions.size(), saved.meshes[0].geometry.positions.size() );
	EXPECT_EQ( loaded.meshes[1].geometry.polygons.size(), saved.meshes[1].geometry.polygons.size() );
	EXPECT_TRUE( IsClose( loaded.GetMeshMatrix( 1 ), saved.GetMeshMatrix( 1 ), 1e-5f ) );

	EXPECT_TRUE( loaded.bones[0].Editor_bDeform );
	EXPECT_FALSE( loaded.bones[1].Editor_bDeform );
	EXPECT_FALSE( loaded.meshStates[0].bHidden );
	EXPECT_TRUE( loaded.meshStates[1].bHidden );
	EXPECT_EQ( loaded.meshStates[0].primitive.shape, PrimitiveShape::Cube );
	EXPECT_TRUE( loaded.meshStates[0].primitive.size == Vec3( 1.0f, 2.0f, 3.0f ) );
	EXPECT_EQ( loaded.meshStates[1].primitive.shape, PrimitiveShape::Cylinder );
	EXPECT_FLOAT_EQ( loaded.meshStates[1].primitive.radius, 0.3f );
	EXPECT_EQ( loaded.meshStates[1].primitive.segments, 32u );
	EXPECT_TRUE( loaded.meshStates[1].primitive.topScale == Vec2( 0.5f, 0.75f ) );

	ASSERT_EQ( loaded.materials.size(), 1u );
	EXPECT_EQ( loaded.materials[0].name, "metal" );
	EXPECT_FLOAT_EQ( loaded.materials[0].roughness, 0.25f );
	EXPECT_FLOAT_EQ( loaded.materials[0].metallic, 1.0f );
	EXPECT_TRUE( loaded.materials[0].bTwoSided );
	EXPECT_TRUE( loaded.materialLibraries == std::vector<std::string>{ "testProps.mtl" } );
	EXPECT_TRUE( loaded.meshes[0].geometry.GetMaterialSlots() == std::vector<std::string>{ "metal" } );

	ASSERT_EQ( loaded.collider.bodies.size(), 2u );
	EXPECT_EQ( loaded.collider.bodies[1].bone, 1u );
	EXPECT_EQ( loaded.collider.bodies[1].Editor_boneLabel, "Cylinder" );
	ASSERT_EQ( loaded.collider.joints.size(), 1u );
	EXPECT_EQ( loaded.collider.joints[0].cone, 0.5f );
	const std::vector<const ColliderShape*> shapes = loaded.collider.GetShapes();
	ASSERT_EQ( shapes.size(), 2u );
	EXPECT_TRUE( shapes[1]->Editor_settings.planes == shape.Editor_settings.planes );
	EXPECT_EQ( shapes[1]->density, 3.0f );
	EXPECT_EQ( shapes[0]->Editor_settings.maxCorners, 12u );
	ASSERT_EQ( shapes[0]->Editor_settings.cuts.size(), 1u );
	EXPECT_EQ( shapes[0]->Editor_settings.cuts[0].side, 3u );
	EXPECT_TRUE( shapes[0]->Editor_settings.meshes == std::vector<std::string>{ "Cube" } );
	EXPECT_TRUE( shapes[0]->hull.GetCorners() == shape.hull.GetCorners() );
}

TEST( GModelFileTests, AnFbxWithoutTheEditorsNodeIsntAGModel )
{
	EditableModelSource source;
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ), Matrix44() );
	const std::string path = GetTestPath( "gmodelFile_tests.fbx" );
	ASSERT_TRUE( FbxFile::Export( path, source ) );

	EditableModelSource loaded;
	EXPECT_FALSE( GModelFile::Load( path, loaded ) );
	EXPECT_TRUE( loaded.meshes.empty() );
	std::filesystem::remove( path );
}

TEST( GModelFileTests, TheProjectsGModelsAreResourcesBesideItsModels )
{
	const std::filesystem::path project = std::filesystem::temp_directory_path() / "gmodelFile_tests_project";
	std::filesystem::remove_all( project );
	std::filesystem::create_directories( project / "models" );

	EditableModelSource source;
	source.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ), Matrix44() );
	ASSERT_TRUE( GModelFile::Save( ( project / "models" / "testRobot.gmodel" ).string(), source ) );
	ASSERT_TRUE( FbxFile::Export( ( project / "models" / "testRobot.fbx" ).string(), source ) );

	ResourceManager resources;
	ASSERT_TRUE( resources.Init( "", project.string() ) );
	EXPECT_TRUE( resources.GetResourceNames<GModel>() == std::vector<std::string>{ "testRobot" } );
	const shared<GModel> found = resources.FindResource<GModel>( "testRobot" );
	ASSERT_NE( found, nullptr );
	EXPECT_EQ( std::filesystem::path( found->GetPath() ).extension(), ".gmodel" );

	// Note: A file that is saved later is also found by name
	ASSERT_TRUE( GModelFile::Save( ( project / "models" / "testArm.gmodel" ).string(), source ) );
	EXPECT_EQ( resources.Editor_AddFile( ( project / "models" / "testArm.gmodel" ).string() ), "testArm" );
	EXPECT_EQ( resources.GetResourceNames<GModel>().size(), 2u );

	resources.Shutdown();
	std::filesystem::remove_all( project );
}

TEST( GModelFileTests, AFileWithTheBonesInAnotherOrderKeepsWhatIsOnEachOne )
{
	// Note: Saved like before the bones were kept sorted, with the elbow at the end
	EditableModelSource saved;
	const u32           arm = saved.AddBone( "Arm", ModelSource::kNoIndex, ScaledTransform(), true );
	const u32           leg = saved.AddBone( "Leg", ModelSource::kNoIndex, ScaledTransform(), true );
	saved.AddMesh( "Cube", PolygonPrimitives::MakeCube( 2.0f ), Matrix44(), PrimitiveParameters::Make( PrimitiveShape::Cube ) );
	const u32 elbow                 = saved.AddBone( "Elbow", arm, ScaledTransform(), true );
	saved.meshStates[0].bHidden     = true;
	saved.bones[leg].Editor_bDeform = false;
	ColliderShape shape;
	shape.hull         = ConvexHull( saved.meshes[0].geometry.positions );
	ColliderBody& body = saved.collider.bodies.emplace_back();
	body.shapes.push_back( shape );
	body.bone             = elbow;
	body.Editor_boneLabel = "Elbow";

	const std::string path = GetTestPath( "gmodelFile_order_tests.gmodel" );
	ASSERT_TRUE( GModelFile::Save( path, saved ) );
	EditableModelSource loaded;
	ASSERT_TRUE( GModelFile::Load( path, loaded ) );
	std::filesystem::remove( path );

	EXPECT_EQ( loaded.FindBone( "Elbow" ), 1u );
	EXPECT_FALSE( loaded.bones[loaded.FindBone( "Leg" )].Editor_bDeform );
	EXPECT_TRUE( loaded.bones[loaded.FindBone( "Elbow" )].Editor_bDeform );
	ASSERT_EQ( loaded.meshStates.size(), 1u );
	EXPECT_TRUE( loaded.meshStates[0].bHidden );
	EXPECT_EQ( loaded.meshes[0].bone, loaded.FindBone( "Cube" ) );
	ASSERT_EQ( loaded.collider.bodies.size(), 1u );
	EXPECT_EQ( loaded.collider.bodies[0].bone, 1u );
}
