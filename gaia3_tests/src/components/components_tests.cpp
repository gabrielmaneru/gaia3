#include "testHelpers.h"

#include <app/app.h>
#include <app/components/animationComponent.h>
#include <app/components/cameraComponent.h>
#include <app/components/lightComponent.h>
#include <app/components/modelComponent.h>
#include <app/scene/level.h>
#include <core/gfx/material.h>
#include <core/gfx/model.h>
#include <core/gfx/renderer/drawList.h>
#include <core/math/mathHelpers.h>
#include <core/math/quaternionTransforms.h>
#include <core/math/vectorTransforms.h>

#include <algorithm>
#include <math.h>
#include <type_traits>

namespace
{
Vec3 FrontFromAngles( float yaw, float pitch )
{
	const float cosPitch = cosf( ToRadians( pitch ) );
	return Vec3( cosf( ToRadians( yaw ) ) * cosPitch, sinf( ToRadians( pitch ) ), sinf( ToRadians( yaw ) ) * cosPitch );
}
} // namespace

TEST( FreeCameraComponentTests, AddingTheComponentKeepsTheEntityRotation )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	const Quat rotation = MakeLookAtQuat( Normalize( Vec3( 0.3f, 0.4f, 0.8f ) ), Vec3::V_Up );
	entity->SetRotation( rotation );

	entity->AddComponent<FreeCameraComponent>();

	EXPECT_EQ( entity->GetRotation().x, rotation.x );
	EXPECT_EQ( entity->GetRotation().y, rotation.y );
	EXPECT_EQ( entity->GetRotation().z, rotation.z );
	EXPECT_EQ( entity->GetRotation().w, rotation.w );
}

TEST( FreeCameraComponentTests, AnglesAreDerivedFromTheEntityRotation )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	entity->SetRotation( MakeLookAtQuat( FrontFromAngles( 60.0f, -20.0f ), Vec3::V_Up ) );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();

	EXPECT_NEAR( camera->GetYaw(), 60.0f, 1e-2f );
	EXPECT_NEAR( camera->GetPitch(), -20.0f, 1e-2f );
}

TEST( FreeCameraComponentTests, IdentityRotationLooksAlongTheFrontAxis )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();

	EXPECT_NEAR( camera->GetYaw(), -90.0f, 1e-3f );
	EXPECT_NEAR( camera->GetPitch(), 0.0f, 1e-3f );
}

TEST( FreeCameraComponentTests, SetRotationAnglesUpdatesTheEntityRotation )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();
	camera->SetRotationAngles( 45.0f, -20.0f );

	const Quat rotation = entity->GetRotation();

	EXPECT_TRUE( IsClose( rotation.Rotate( Vec3::V_Front ), FrontFromAngles( 45.0f, -20.0f ), 1e-4f ) );
	EXPECT_NEAR( rotation.Rotate( Vec3::V_Right ).y, 0.0f, 1e-4f );
}

TEST( FreeCameraComponentTests, PitchIsClampedToAvoidLookingStraightUp )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();

	camera->SetRotationAngles( 0.0f, 120.0f );
	EXPECT_FLOAT_EQ( camera->GetPitch(), 89.0f );

	camera->SetRotationAngles( 0.0f, -120.0f );
	EXPECT_FLOAT_EQ( camera->GetPitch(), -89.0f );
}

TEST( FreeCameraComponentTests, AnglesRoundTripThroughTheRotationWithoutMoving )
{
	const float angles[][2] = { { 90.0f, 0.0f }, { 60.0f, 0.0f }, { 45.0f, -20.0f }, { -135.0f, 40.0f }, { 170.0f, 80.0f } };

	for( const auto& pair : angles )
	{
		Level   level;
		Entity* source = level.CreateEntity( "Source" );

		shared<FreeCameraComponent> sourceCamera = source->AddComponent<FreeCameraComponent>();
		sourceCamera->SetRotationAngles( pair[0], pair[1] );

		Entity* restored = level.CreateEntity( "Restored" );
		restored->SetRotation( source->GetRotation() );

		shared<FreeCameraComponent> restoredCamera = restored->AddComponent<FreeCameraComponent>();
		EXPECT_NEAR( restoredCamera->GetYaw(), pair[0], 1e-2f );
		EXPECT_NEAR( restoredCamera->GetPitch(), pair[1], 1e-2f );

		const Quat before = restored->GetRotation();
		restoredCamera->SetRotationAngles( restoredCamera->GetYaw(), restoredCamera->GetPitch() );
		EXPECT_NEAR( fabsf( Dot( before, restored->GetRotation() ) ), 1.0f, 1e-5f );
	}
}

TEST( FreeCameraComponentTests, YawAndPitchAreNotSaved )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );
	entity->AddComponent<FreeCameraComponent>();

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );

	EXPECT_FALSE( json[0]["m_Data"].isMember( "m_Yaw" ) );
	EXPECT_FALSE( json[0]["m_Data"].isMember( "m_Pitch" ) );
}

TEST( FreeCameraComponentTests, PlanesAreSavedAndUsedByTheProjection )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();
	camera->SetNearPlane( 0.5f );
	camera->SetFarPlane( 50.0f );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );
	EXPECT_FLOAT_EQ( json[0]["m_Data"]["m_NearPlane"].asFloat(), 0.5f );
	EXPECT_FLOAT_EQ( json[0]["m_Data"]["m_FarPlane"].asFloat(), 50.0f );

	// Note: A point on the near plane has a depth of -1, and one on the far plane has 1
	const Matrix44 projection = camera->GetProjectionMatrix( rect{ 100, 100 } );
	const Vec4     nearClip   = projection * Vec4( 0.0f, 0.0f, -0.5f, 1.0f );
	const Vec4     farClip    = projection * Vec4( 0.0f, 0.0f, -50.0f, 1.0f );
	EXPECT_NEAR( nearClip.z / nearClip.w, -1.0f, 1e-4f );
	EXPECT_NEAR( farClip.z / farClip.w, 1.0f, 1e-4f );
}

TEST( FreeCameraComponentTests, SavedLevelRestoresWhereTheCameraWasLooking )
{
	ScopedTempDir     directory;
	const std::string path = directory.PathTo( "testCamera.lvl" );
	{
		Level   saved;
		Entity* entity = saved.CreateEntity( "Camera" );

		shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();
		camera->SetRotationAngles( 45.0f, -20.0f );
		ASSERT_TRUE( saved.Editor_SaveAs( path ) );
	}

	Level loaded( path );
	ASSERT_TRUE( loaded.Load() );

	Entity* entity = loaded.FindEntity( 1 );
	ASSERT_NE( entity, nullptr );
	EXPECT_TRUE( IsClose( entity->GetRotation().Rotate( Vec3::V_Front ), FrontFromAngles( 45.0f, -20.0f ), 1e-4f ) );
	EXPECT_NEAR( entity->GetComponent<FreeCameraComponent>()->GetYaw(), 45.0f, 1e-2f );
	EXPECT_NEAR( entity->GetComponent<FreeCameraComponent>()->GetPitch(), -20.0f, 1e-2f );
}

TEST( FreeCameraComponentTests, YawAndPitchInOldLevelFilesAreIgnored )
{
	ScopedTempDir directory;

	Level level( directory.Write( "testOld.lvl", R"({
		"m_Entities": [ {
			"m_Name": "Camera",
			"m_SerializedComponents": [ { "m_TypeName": "FreeCameraComponent", "m_Data": { "m_Yaw": 10.0, "m_Pitch": 5.0 } } ]
		} ]
	})" ) );

	ASSERT_TRUE( level.Load() );

	EXPECT_NEAR( level.FindEntity( 1 )->GetComponent<FreeCameraComponent>()->GetYaw(), -90.0f, 1e-3f );
}

TEST( FreeCameraComponentTests, SpeedsAreSharedAndNotSaved )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );
	entity->AddComponent<FreeCameraComponent>();

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );

	EXPECT_FALSE( json[0]["m_Data"].isMember( "m_LinearSpeed" ) );
	EXPECT_FALSE( json[0]["m_Data"].isMember( "m_AngularSpeed" ) );

	FreeCameraComponent::SetLinearSpeed( 0.5f );
	FreeCameraComponent::SetAngularSpeed( 1.5f );
	EXPECT_EQ( FreeCameraComponent::GetLinearSpeed(), 0.5f );
	EXPECT_EQ( FreeCameraComponent::GetAngularSpeed(), 1.5f );

	// Note: Puts the defaults back for the other tests
	FreeCameraComponent::SetLinearSpeed( FreeCameraComponent::kDefaultLinearSpeed );
	FreeCameraComponent::SetAngularSpeed( FreeCameraComponent::kDefaultAngularSpeed );
}

TEST( FreeCameraComponentTests, SpeedsInOldLevelFilesAreIgnored )
{
	ScopedTempDir directory;

	Level level( directory.Write( "testOld.lvl", R"({
		"m_Entities": [ {
			"m_Name": "Camera",
			"m_SerializedComponents": [ { "m_TypeName": "FreeCameraComponent", "m_Data": { "m_LinearSpeed": 3.0, "m_AngularSpeed": 4.0 } } ]
		} ]
	})" ) );

	ASSERT_TRUE( level.Load() );

	EXPECT_EQ( FreeCameraComponent::GetLinearSpeed(), FreeCameraComponent::kDefaultLinearSpeed );
	EXPECT_EQ( FreeCameraComponent::GetAngularSpeed(), FreeCameraComponent::kDefaultAngularSpeed );
}

TEST( FreeCameraComponentTests, ViewMatrixMovesTheCameraToTheOrigin )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );
	entity->SetPosition( Vec3( 1.0f, 2.0f, -3.0f ) );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();

	const Matrix44 view = camera->GetViewMatrix();
	const Vec4     position( entity->GetPosition(), 1.0f );

	EXPECT_NEAR( Dot( view.GetRow( 0 ), position ), 0.0f, 1e-5f );
	EXPECT_NEAR( Dot( view.GetRow( 1 ), position ), 0.0f, 1e-5f );
	EXPECT_NEAR( Dot( view.GetRow( 2 ), position ), 0.0f, 1e-5f );
}

TEST( FreeCameraComponentTests, ProjectionKeepsHorizontalFovAcrossAspectRatios )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();

	const Matrix44 wide   = camera->GetProjectionMatrix( rect{ 1600, 900 } );
	const Matrix44 square = camera->GetProjectionMatrix( rect{ 900, 900 } );

	EXPECT_NEAR( wide.m00, 1.0f, 1e-5f );
	EXPECT_NEAR( square.m00, 1.0f, 1e-5f );
	EXPECT_NEAR( wide.m11, 1600.0f / 900.0f, 1e-5f );
	EXPECT_NEAR( square.m11, 1.0f, 1e-5f );
}

TEST( FreeCameraComponentTests, PlanesTypedOutOfOrderStillGiveAProjection )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();
	camera->SetNearPlane( 0.0f );
	camera->SetFarPlane( -5.0f );

	// Note: The near plane is kept at the smallest value and the far one at twice that, so a point between them can be seen
	const Matrix44 projection = camera->GetProjectionMatrix( rect{ 100, 100 } );
	const float    middle     = CameraComponent::kMinNearPlane * 1.5f;
	const Vec4     clip       = projection * Vec4( 0.0f, 0.0f, -middle, 1.0f );
	EXPECT_GT( clip.z / clip.w, -1.0f );
	EXPECT_LT( clip.z / clip.w, 1.0f );
}

TEST( FreeCameraComponentTests, TheViewIgnoresTheEntitysScale )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );
	entity->SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
	entity->SetScale( Vec3( 0.0f, 2.0f, 2.0f ) );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();
	const Vec4                  origin = camera->GetViewMatrix() * Vec4( 1.0f, 2.0f, 3.0f, 1.0f );
	EXPECT_TRUE( IsClose( Vec3( origin ), Vec3::V_Zero, 1e-5f ) );
}

// Note: Checked at compile time
static_assert( std::is_abstract_v<Component> );
static_assert( std::is_abstract_v<CameraComponent> );
static_assert( std::is_abstract_v<LightComponent> );
static_assert( !std::is_default_constructible_v<Component> );
static_assert( !std::is_default_constructible_v<CameraComponent> );
static_assert( !std::is_default_constructible_v<LightComponent> );

static_assert( std::is_default_constructible_v<FreeCameraComponent> );
static_assert( std::is_default_constructible_v<OrbitCameraComponent> );
static_assert( std::is_default_constructible_v<DirectionalLightComponent> );
static_assert( std::is_default_constructible_v<PointLightComponent> );
static_assert( std::is_default_constructible_v<ModelComponent> );
static_assert( std::is_default_constructible_v<AnimationComponent> );

TEST( CameraComponentTests, BothCameraTypesAreCamerasAndRegisteredComponents )
{
	const std::vector<std::string> names = ComponentFactory::Editor_GetRegisteredTypeNames();
	EXPECT_NE( std::find( names.begin(), names.end(), "FreeCameraComponent" ), names.end() );
	EXPECT_NE( std::find( names.begin(), names.end(), "OrbitCameraComponent" ), names.end() );

	EXPECT_EQ( std::find( names.begin(), names.end(), "CameraComponent" ), names.end() );

	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<FreeCameraComponent> freeCamera = entity->AddComponent<FreeCameraComponent>();
	const CameraComponent&      camera     = *freeCamera;
	EXPECT_FLOAT_EQ( camera.GetHorizontalFOV(), 90.0f );
	EXPECT_EQ( App::GetRenderer().GetCamera(), static_cast<const RenderCamera*>( freeCamera.get() ) );

	entity->RemoveComponent( freeCamera.get() );
	EXPECT_EQ( App::GetRenderer().GetCamera(), nullptr );
}

TEST( OrbitCameraComponentTests, LooksAtItsTargetFromItsDistance )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<OrbitCameraComponent> orbit = entity->AddComponent<OrbitCameraComponent>();
	orbit->SetOrbit( Vec3( 1.0f, 2.0f, 3.0f ), 10.0f, 0.0f, 0.0f );

	// Note: With a yaw and pitch of 0 the camera looks along -Z, so it is 10 units toward +Z from the target
	EXPECT_TRUE( IsClose( entity->GetPosition(), Vec3( 1.0f, 2.0f, 13.0f ), 1e-4f ) );
	EXPECT_TRUE( IsClose( entity->GetRotation().Rotate( Vec3::V_Front ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-4f ) );

	orbit->SetOrbit( Vec3::V_Zero, 4.0f, 90.0f, 0.0f );
	EXPECT_TRUE( IsClose( entity->GetPosition(), Vec3( 4.0f, 0.0f, 0.0f ), 1e-4f ) );
}

TEST( OrbitCameraComponentTests, LookingStraightDownKeepsWhatWasAheadUpTheScreen )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<OrbitCameraComponent> orbit = entity->AddComponent<OrbitCameraComponent>();
	orbit->SetOrbit( Vec3::V_Zero, 1.0f, 0.0f, -120.0f );
	EXPECT_FLOAT_EQ( orbit->GetPitch(), -90.0f );

	// Note: A view from the top, with X to the right and -Z up
	const Quat rotation = entity->GetRotation();
	EXPECT_TRUE( IsClose( rotation.Rotate( Vec3::V_Front ), Vec3( 0.0f, -1.0f, 0.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( rotation.Rotate( Vec3::V_Up ), Vec3( 0.0f, 0.0f, -1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( rotation.Rotate( Vec3::V_Right ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );

	// Note: A view from below, where X is still to the right
	orbit->SetOrbit( Vec3::V_Zero, 1.0f, 0.0f, 90.0f );
	EXPECT_TRUE( IsClose( entity->GetRotation().Rotate( Vec3::V_Up ), Vec3( 0.0f, 0.0f, 1.0f ), 1e-5f ) );
	EXPECT_TRUE( IsClose( entity->GetRotation().Rotate( Vec3::V_Right ), Vec3( 1.0f, 0.0f, 0.0f ), 1e-5f ) );
}

TEST( OrbitCameraComponentTests, OrthographicSeesTheTargetsPlaneAsWideAsPerspectiveDoes )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<OrbitCameraComponent> orbit = entity->AddComponent<OrbitCameraComponent>();
	orbit->SetOrbit( Vec3::V_Zero, 10.0f, 0.0f, 0.0f );
	EXPECT_FLOAT_EQ( orbit->GetViewHalfWidth(), 10.0f );

	auto toScreen = [&]( const Vec3& point ) {
		const Vec4 clip = orbit->GetProjectionMatrix( rect{ 200, 100 } ) * orbit->GetViewMatrix() * Vec4( point, 1.0f );
		return Vec3( clip.x / clip.w, clip.y / clip.w, clip.z / clip.w );
	};
	EXPECT_NEAR( toScreen( Vec3( 10.0f, 0.0f, 0.0f ) ).x, 1.0f, 1e-5f );
	EXPECT_LT( toScreen( Vec3( 10.0f, 0.0f, -30.0f ) ).x, 0.5f );

	// Note: Far things have the same size, a canvas twice as wide sees half the height, and what is behind the camera can be seen
	orbit->SetOrthographic( true );
	EXPECT_NEAR( toScreen( Vec3( 10.0f, 0.0f, 0.0f ) ).x, 1.0f, 1e-5f );
	EXPECT_NEAR( toScreen( Vec3( 10.0f, 0.0f, -30.0f ) ).x, 1.0f, 1e-5f );
	EXPECT_NEAR( toScreen( Vec3( 0.0f, 5.0f, 0.0f ) ).y, 1.0f, 1e-5f );
	EXPECT_LT( fabsf( toScreen( Vec3( 0.0f, 0.0f, 15.0f ) ).z ), 1.0f );
}

TEST( OrbitCameraComponentTests, OrthographicIsSaved )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );
	entity->AddComponent<OrbitCameraComponent>()->SetOrthographic( true );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );
	EXPECT_TRUE( json[0]["m_Data"]["m_bOrthographic"].asBool() );
}

TEST( OrbitCameraComponentTests, FramingSeesTheWholeBox )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<OrbitCameraComponent> orbit = entity->AddComponent<OrbitCameraComponent>();
	orbit->SetHorizontalFOV( 70.0f );

	BoundingBox box;
	box.Add( Vec3( -1.0f, 0.0f, -2.0f ) );
	box.Add( Vec3( 3.0f, 2.0f, 2.0f ) );
	orbit->Editor_Frame( box );

	EXPECT_TRUE( IsClose( orbit->GetTarget(), Vec3( 1.0f, 1.0f, 0.0f ), 1e-5f ) );

	EXPECT_GT( orbit->GetDistance(), box.GetRadius() );
	const Matrix44 viewProjection = orbit->GetProjectionMatrix( rect{ 1600, 1000 } ) * orbit->GetViewMatrix();
	for( const Vec3& vertex : { box.min, box.max, Vec3( box.min.x, box.max.y, box.min.z ), Vec3( box.max.x, box.min.y, box.max.z ) } )
	{
		const Vec4 clip = viewProjection * Vec4( vertex, 1.0f );
		ASSERT_GT( clip.w, 0.0f );
		EXPECT_LE( fabsf( clip.x / clip.w ), 1.0f );
		EXPECT_LE( fabsf( clip.y / clip.w ), 1.0f );
	}

	const float distance = orbit->GetDistance();
	orbit->Editor_Frame( BoundingBox() );
	EXPECT_FLOAT_EQ( orbit->GetDistance(), distance );
}

TEST( OrbitCameraComponentTests, ItsPlanesFollowItsDistance )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<OrbitCameraComponent> orbit = entity->AddComponent<OrbitCameraComponent>();
	orbit->SetOrbit( Vec3::V_Zero, 1000.0f, 0.0f, 0.0f );

	const Matrix44 viewProjection = orbit->GetProjectionMatrix( rect{ 100, 100 } ) * orbit->GetViewMatrix();
	const Vec4     clip           = viewProjection * Vec4( 0.0f, 0.0f, -1000.0f, 1.0f );
	EXPECT_LT( clip.z / clip.w, 1.0f );

	const CameraComponent& camera = *orbit;
	EXPECT_FLOAT_EQ( camera.GetNearPlane(), 1.0f );
	EXPECT_FLOAT_EQ( camera.GetFarPlane(), 100000.0f );
}

TEST( OrbitCameraComponentTests, LookingFromAPlaceKeepsTheView )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<OrbitCameraComponent> orbit     = entity->AddComponent<OrbitCameraComponent>();
	const Vec3                   position  = Vec3( 1.0f, 2.0f, 3.0f );
	const Vec3                   direction = Normalize( Vec3( 0.3f, -0.5f, -0.8f ) );
	orbit->Editor_LookFrom( position, direction, 4.0f );

	EXPECT_TRUE( IsClose( entity->GetPosition(), position, 1e-4f ) );
	EXPECT_TRUE( IsClose( entity->GetRotation().Rotate( Vec3::V_Front ), direction, 1e-4f ) );
	EXPECT_TRUE( IsClose( orbit->GetTarget(), position + direction * Scalar( 4.0f ), 1e-4f ) );
	EXPECT_FLOAT_EQ( orbit->GetDistance(), 4.0f );
}

TEST( OrbitCameraComponentTests, AFreeCameraTakesOverTheSameView )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	entity->AddComponent<OrbitCameraComponent>()->SetOrbit( Vec3( 1.0f, 0.0f, 0.0f ), 6.0f, 40.0f, -30.0f );
	const ScaledTransform orbitView = entity->GetTransform();
	ASSERT_TRUE( entity->RemoveComponent<OrbitCameraComponent>() );

	shared<FreeCameraComponent> free = entity->AddComponent<FreeCameraComponent>();
	EXPECT_TRUE( IsClose( entity->GetPosition(), orbitView.position, 1e-5f ) );
	EXPECT_TRUE( IsClose( entity->GetRotation().Rotate( Vec3::V_Front ), orbitView.rotation.Rotate( Vec3::V_Front ), 1e-5f ) );
	EXPECT_NEAR( free->GetPitch(), -30.0f, 1e-3f );
}

TEST( OrbitCameraComponentTests, FramingDistanceMatchesFrame )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<OrbitCameraComponent> orbit = entity->AddComponent<OrbitCameraComponent>();
	orbit->SetHorizontalFOV( 70.0f );

	BoundingBox box;
	box.Add( Vec3( -1.0f, 0.0f, -2.0f ) );
	box.Add( Vec3( 3.0f, 2.0f, 2.0f ) );
	orbit->Editor_Frame( box );

	EXPECT_FLOAT_EQ( orbit->GetDistance(), OrbitCameraComponent::Editor_GetFramingDistance( box, 70.0f ) );
}

TEST( ModelComponentTests, ModelMatrixFollowsTheEntityTransform )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	model->SetModel( "missing.obj" );

	entity->SetPosition( Vec3( 1.0f, 2.0f, 3.0f ) );
	entity->SetScale( Vec3( 2.0f, 2.0f, 2.0f ) );

	const Matrix44 matrix = model->GetModelMatrix();

	EXPECT_FLOAT_EQ( matrix.m03, 1.0f );
	EXPECT_FLOAT_EQ( matrix.m13, 2.0f );
	EXPECT_FLOAT_EQ( matrix.m23, 3.0f );
	EXPECT_FLOAT_EQ( matrix.m00, 2.0f );
}

TEST( ModelComponentTests, DrawWithoutAResourceDoesNothing )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	model->SetModel( "missing.obj" );

	const Renderable& renderable = *model;
	DrawList          list;
	list.Gather( renderable, DrawList::GetPassBit( DrawPass::Main ) );
	EXPECT_TRUE( list.GetDrawables().empty() );
}

TEST( ModelComponentTests, AModelWithoutAResourceHasNoSkeletonOrPose )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	model->SetModel( "missing.obj" );

	Renderable& renderable = *model;
	renderable.PrepareDraw();
	EXPECT_EQ( model->GetModel(), nullptr );
	EXPECT_EQ( entity->GetSkeleton(), nullptr );
	EXPECT_TRUE( model->GetPalette().IsEmpty() );
}

TEST( ModelComponentTests, NoAnimationIsSavedWithTheModel )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );
	entity->AddComponent<ModelComponent>()->SetModel( "testCube" );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );
	EXPECT_FALSE( json[0]["m_Data"].isMember( "m_Animation" ) );
	EXPECT_FALSE( json[0]["m_Data"].isMember( "m_bLoopAnimation" ) );
	EXPECT_FALSE( json[0]["m_Data"].isMember( "m_AnimationSpeed" ) );
}

TEST( AnimationComponentTests, TheAnimationIsSaved )
{
	Level                      level;
	Entity*                    entity    = level.CreateEntity( "Model" );
	shared<AnimationComponent> animation = entity->AddComponent<AnimationComponent>();
	animation->SetAnimation( "fly" );
	animation->SetLoopAnimation( false );
	animation->SetAnimationSpeed( 2.0f );
	animation->SetFadeSeconds( 0.25f );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );
	EXPECT_EQ( json[0]["m_TypeName"].asString(), "AnimationComponent" );
	EXPECT_EQ( json[0]["m_Data"]["m_Animation"].asString(), "fly" );
	EXPECT_FALSE( json[0]["m_Data"]["m_bLoopAnimation"].asBool() );
	EXPECT_FLOAT_EQ( json[0]["m_Data"]["m_AnimationSpeed"].asFloat(), 2.0f );
	EXPECT_FLOAT_EQ( json[0]["m_Data"]["m_FadeSeconds"].asFloat(), 0.25f );

	// Note: A blend space isn't saved, and the clip stays as it was
	animation->SetBlendSpace( BlendSpace{ { { "walk", 1.0f } } } );
	Json::Value withSpace;
	ASSERT_TRUE( entity->SerializeComponents( withSpace ) );
	EXPECT_EQ( withSpace, json );
}

TEST( AnimationComponentTests, WithoutAModelComponentItDoesNothing )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Animated" );

	shared<AnimationComponent> animation = entity->AddComponent<AnimationComponent>();
	animation->SetAnimation( "fly" );
	entity->Update( 0.05f );
	EXPECT_EQ( animation->GetAnimationTime(), 0.0 );

	// Note: A ModelComponent whose model doesn't load doesn't change anything
	entity->AddComponent<ModelComponent>()->SetModel( "missing" );
	entity->Update( 0.05f );
	EXPECT_EQ( animation->GetAnimationTime(), 0.0 );
	EXPECT_EQ( entity->GetSkeleton(), nullptr );

	EXPECT_TRUE( entity->RemoveComponent<AnimationComponent>() );
}

TEST( AnimationComponentTests, ChangingTheClipStartsItAgain )
{
	Level                      level;
	shared<AnimationComponent> animation = level.CreateEntity( "Animated" )->AddComponent<AnimationComponent>();
	animation->SetAnimation( "fly" );

	Component& component = *animation;
	component.Editor_OnPropertyChanged( "m_Animation" );
	EXPECT_EQ( animation->GetAnimationTime(), 0.0 );
}

TEST( AnimationComponentTests, ALevelLoadsItBeforeOrAfterTheModel )
{
	ScopedTempDir directory;

	Level level( directory.Write( "testAnimated.lvl", R"({
		"m_Entities": [ {
			"m_Name": "Animated",
			"m_SerializedComponents": [
				{ "m_TypeName": "AnimationComponent", "m_Data": { "m_Animation": "fly", "m_bLoopAnimation": false, "m_AnimationSpeed": 0.5 } },
				{ "m_TypeName": "ModelComponent", "m_Data": { "m_Model": "missing" } }
			]
		} ]
	})" ) );

	LogCapture log;
	ASSERT_TRUE( level.Load() );

	Entity* entity = level.FindEntity( 1 );
	ASSERT_NE( entity, nullptr );
	EXPECT_NE( entity->GetComponent<AnimationComponent>(), nullptr );
	EXPECT_NE( entity->GetComponent<ModelComponent>(), nullptr );
	entity->Update( 0.05f );
}

TEST( AnimationComponentTests, OldLevelsWithTheAnimationOnTheModelStillLoad )
{
	ScopedTempDir directory;

	Level level( directory.Write( "testOld.lvl", R"({
		"m_Entities": [ {
			"m_Name": "Old",
			"m_SerializedComponents": [ { "m_TypeName": "ModelComponent", "m_Data": { "m_Model": "missing", "m_Animation": "fly", "m_AnimationSpeed": 2.0 } } ]
		} ]
	})" ) );

	LogCapture log;
	ASSERT_TRUE( level.Load() );
	EXPECT_EQ( level.FindEntity( 1 )->GetComponent<AnimationComponent>(), nullptr );
}

TEST( ModelComponentTests, ModelIsSavedAsAResourceName )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );
	entity->AddComponent<ModelComponent>()->SetModel( "testCube.obj" );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );

	EXPECT_EQ( json[0]["m_TypeName"].asString(), "ModelComponent" );
	EXPECT_EQ( json[0]["m_Data"]["m_Model"].asString(), "testCube.obj" );
}

TEST( ModelComponentTests, EmptyModelIsValidAndLogsNothing )
{
	Level      level;
	Entity*    entity = level.CreateEntity( "Model" );
	LogCapture log;

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();

	EXPECT_FALSE( log.Contains( "error" ) );

	const Renderable& renderable = *model;
	DrawList          list;
	list.Gather( renderable, DrawList::GetPassBit( DrawPass::Main ) );
	EXPECT_TRUE( list.GetDrawables().empty() );
}

TEST( ModelComponentTests, EmptyResourcesStayValidAsPropertiesChange )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();

	LogCapture log;
	model->SetModel( "" );
	model->SetMaterialOverride( "" );
	model->Editor_OnPropertyChanged( "m_Model" );
	model->Editor_OnPropertyChanged( "m_MaterialOverride" );

	EXPECT_FALSE( log.Contains( "error" ) );
	EXPECT_FALSE( log.Contains( "warning" ) );

	const Renderable& renderable = *model;
	DrawList          list;
	list.Gather( renderable, DrawList::GetPassBit( DrawPass::Main ) );
	EXPECT_TRUE( list.GetDrawables().empty() );
}

TEST( ModelComponentTests, AnEmptyModelKeepsItsOverride )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	model->SetMaterialOverride( "error" );
	model->Editor_OnPropertyChanged( "m_Model" );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );
	EXPECT_EQ( json[0]["m_Data"]["m_Model"].asString(), "" );
	EXPECT_EQ( json[0]["m_Data"]["m_MaterialOverride"].asString(), "error" );
}

TEST( ModelComponentTests, MaterialOverrideIsSavedAsAResourceName )
{
	Level                  level;
	Entity*                entity = level.CreateEntity( "Model" );
	shared<ModelComponent> model  = entity->AddComponent<ModelComponent>();
	model->SetModel( "testCube" );
	model->SetMaterialOverride( "error" );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );

	EXPECT_EQ( json[0]["m_Data"]["m_Model"].asString(), "testCube" );
	EXPECT_EQ( json[0]["m_Data"]["m_MaterialOverride"].asString(), "error" );
}

TEST( ModelComponentTests, IsVisibleUntilHiddenAndSavesIt )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	EXPECT_TRUE( model->IsVisible() );
	model->SetVisible( false );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );

	Entity* loaded = level.CreateEntity( "Loaded" );
	ASSERT_TRUE( loaded->DeserializeComponents( json ) );
	ASSERT_NE( loaded->GetComponent<ModelComponent>(), nullptr );
	EXPECT_FALSE( loaded->GetComponent<ModelComponent>()->IsVisible() );
}

TEST( ModelComponentTests, ClearingTheMaterialOverrideSavesItEmpty )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	model->SetMaterialOverride( "error" );
	model->SetMaterialOverride( "" );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );
	EXPECT_EQ( json[0]["m_Data"]["m_MaterialOverride"].asString(), "" );
}

TEST( ModelComponentTests, ChangingTheModelClearsTheMaterialOverride )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	model->SetModel( "testFirst" );
	model->SetMaterialOverride( "error" );
	model->SetModel( "testSecond" );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );
	EXPECT_EQ( json[0]["m_Data"]["m_Model"].asString(), "testSecond" );
	EXPECT_EQ( json[0]["m_Data"]["m_MaterialOverride"].asString(), "" );
}

TEST( ModelComponentTests, SettingTheSameModelKeepsTheMaterialOverride )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	model->SetModel( "testFirst" );
	model->SetMaterialOverride( "error" );
	model->SetModel( "testFirst" );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );
	EXPECT_EQ( json[0]["m_Data"]["m_MaterialOverride"].asString(), "error" );
}

TEST( ModelComponentTests, AnOverrideIsAcceptedWhenTheModelDoesNotUseIt )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	// Note: Without a session the model doesn't load, so it has no library
	EXPECT_TRUE( entity->AddComponent<ModelComponent>()->SetMaterialOverride( "error" ) );
}

TEST( ModelComponentTests, AModelWithoutAResourceIsNeverCulled )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	model->SetModel( "missing.obj" );

	const Renderable& renderable = *model;
	EXPECT_TRUE( renderable.GetWorldBoundingBox().IsEmpty() );
}

TEST( ModelComponentTests, AnUnloadedModelUsesNoMaterialLibrary )
{
	const Model model( "models/testHouse.obj" );

	EXPECT_FALSE( model.UsesMaterialLibrary( Material( "models/testHouse.mtl" ) ) );
}

TEST( ModelComponentTests, SetMaterialOverrideWithoutAnEntityLoadsNothing )
{
	LogCapture log;

	ModelComponent model;
	model.SetMaterialOverride( "test" );

	EXPECT_FALSE( log.Contains( "material test is not available" ) );
}

TEST( ModelComponentTests, MaterialOverrideIsAResourceProperty )
{
	ModelComponent model;

	const rtti::PropertyInfo* property = model.GetTypeInfo().FindProperty( "m_MaterialOverride" );

	ASSERT_NE( property, nullptr );
	EXPECT_EQ( property->ResourceTypeId, GetTypeId<Material>() );
}

TEST( ModelComponentTests, MissingMaterialIsReported )
{
	Level      level;
	Entity*    entity = level.CreateEntity( "Model" );
	LogCapture log;

	entity->AddComponent<ModelComponent>()->SetMaterialOverride( "test" );

	EXPECT_TRUE( log.Contains( "warning: ModelComponent: material test is not available, using error" ) );
}

TEST( ModelComponentTests, LevelsSavedBeforeMaterialsStillLoad )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	Json::Value oldComponent( Json::objectValue );
	oldComponent["m_TypeName"]        = "ModelComponent";
	oldComponent["m_Data"]["m_Model"] = "";

	Json::Value components( Json::arrayValue );
	components.append( oldComponent );

	EXPECT_TRUE( entity->DeserializeComponents( components ) );
	EXPECT_TRUE( entity->HasComponent( "ModelComponent" ) );
}

TEST( ModelComponentTests, MissingModelIsReported )
{
	Level      level;
	Entity*    entity = level.CreateEntity( "Model" );
	LogCapture log;

	entity->AddComponent<ModelComponent>()->SetModel( "missing" );

	EXPECT_TRUE( log.Contains( "error: ModelComponent: failed to load missing" ) );
}

TEST( ModelComponentTests, SetModelWithoutAnEntityLoadsNothing )
{
	LogCapture log;

	ModelComponent model;
	model.SetModel( "missing" );

	EXPECT_FALSE( log.Contains( "failed to load missing" ) );
}

TEST( ModelComponentTests, SetModelSavesTheNewName )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();
	model->SetModel( "testFirst" );
	model->SetModel( "testSecond" );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );
	EXPECT_EQ( json[0]["m_Data"]["m_Model"].asString(), "testSecond" );
}

TEST( ModelComponentTests, ChangingThePropertyResolvesTheNewModel )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Model" );

	shared<ModelComponent> model = entity->AddComponent<ModelComponent>();

	const rtti::PropertyInfo* property = model->GetTypeInfo().FindProperty( "m_Model" );
	ASSERT_NE( property, nullptr );
	ASSERT_NE( property->ResourceTypeId, 0u );

	void* valuePtr = reinterpret_cast<u8*>( static_cast<Component*>( model.get() ) ) + property->Offset;
	ASSERT_TRUE( property->Deserialize( valuePtr, Json::Value( "missing" ) ) );

	LogCapture log;
	model->Editor_OnPropertyChanged( property->Name );

	EXPECT_TRUE( log.Contains( "error: ModelComponent: failed to load missing" ) );
}

TEST( FreeCameraComponentTests, EditingTheTransformUpdatesYawAndPitch )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Camera" );

	shared<FreeCameraComponent> camera = entity->AddComponent<FreeCameraComponent>();

	entity->SetRotation( MakeLookAtQuat( FrontFromAngles( 60.0f, -20.0f ), Vec3::V_Up ) );

	EXPECT_NEAR( camera->GetYaw(), 60.0f, 1e-2f );
	EXPECT_NEAR( camera->GetPitch(), -20.0f, 1e-2f );
}

TEST( FreeCameraComponentTests, ClonedCameraKeepsItsOrientation )
{
	Level   level;
	Entity* source = level.CreateEntity( "Camera" );

	shared<FreeCameraComponent> camera = source->AddComponent<FreeCameraComponent>();
	camera->SetRotationAngles( 45.0f, -20.0f );

	Entity* clone = level.CloneEntity( source->GetId() );
	ASSERT_NE( clone, nullptr );

	const FreeCameraComponent* clonedCamera = clone->GetComponent<FreeCameraComponent>();
	ASSERT_NE( clonedCamera, nullptr );
	EXPECT_NEAR( clonedCamera->GetYaw(), 45.0f, 1e-2f );
	EXPECT_NEAR( clonedCamera->GetPitch(), -20.0f, 1e-2f );
}

// Note: Levels can have been saved with these components
TEST( ComponentsTests, AnEntityHasOneLightAndOneCameraWhateverTheirTypes )
{
	LogCapture log;
	Level      level;
	Entity*    entity = level.CreateEntity( "Lamp" );
	EXPECT_NE( entity->AddComponent<DirectionalLightComponent>(), nullptr );
	EXPECT_FALSE( entity->Editor_CanAddComponent( "PointLightComponent" ) );
	EXPECT_EQ( entity->AddComponent<PointLightComponent>(), nullptr );
	EXPECT_TRUE( log.Contains( "already has a LightComponent" ) );

	// Note: The camera isn't blocked by the light
	EXPECT_NE( entity->AddComponent<OrbitCameraComponent>(), nullptr );
	EXPECT_FALSE( entity->Editor_CanAddComponent( "FreeCameraComponent" ) );
	EXPECT_EQ( entity->AddComponent<FreeCameraComponent>(), nullptr );
	EXPECT_EQ( entity->GetComponents().size(), 2u );

	ASSERT_TRUE( entity->RemoveComponent<DirectionalLightComponent>() );
	EXPECT_NE( entity->AddComponent<PointLightComponent>(), nullptr );
}

TEST( ComponentsTests, LightsAndCamerasHaveTheirBasesProperties )
{
	const auto getNames = []( const rtti::TypeInfo& typeInfo ) {
		std::vector<std::string> names;
		for( size_t i = 0; i < typeInfo.PropertyCount; ++i )
		{
			names.push_back( typeInfo.Properties[i].Name );
		}
		return names;
	};
	EXPECT_EQ( getNames( PointLightComponent::StaticTypeInfo() ), ( std::vector<std::string>{ "m_Color", "m_Intensity", "m_Range" } ) );
	EXPECT_EQ( getNames( DirectionalLightComponent::StaticTypeInfo() ), ( std::vector<std::string>{ "m_Color", "m_Intensity", "m_bCastShadows", "m_ShadowSize", "m_ShadowDepth" } ) );
	EXPECT_EQ( getNames( FreeCameraComponent::StaticTypeInfo() ), ( std::vector<std::string>{ "m_HorizontalFOV", "m_NearPlane", "m_FarPlane" } ) );
	EXPECT_EQ( getNames( OrbitCameraComponent::StaticTypeInfo() ), ( std::vector<std::string>{ "m_HorizontalFOV", "m_Target", "m_Distance", "m_Yaw", "m_Pitch", "m_bOrthographic" } ) );
}
