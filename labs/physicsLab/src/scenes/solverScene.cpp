#include "solverScene.h"

#include "labColliders.h"
#include "labModels.h"

#include <core/app.h>
#include <editor/debugDraw.h>
#include <editor/editorShell.h>
#include <math/conversions.h>
#include <math/matrixTransforms.h>
#include <math/vectorTransforms.h>
#include <physics/collider/boxCollider.h>
#include <physics/collider/capsuleCollider.h>
#include <physics/collider/compoundCollider.h>
#include <physics/collider/cylinderCollider.h>
#include <physics/collider/meshCollider.h>
#include <physics/collider/sphereCollider.h>
#include <physics/shapes/collisionMesh.h>

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <random>
#include <utility>

namespace
{
constexpr float kFloorHeight = -3.0f;

// Note: From the bottom of each ball to the floor
constexpr float kBounceDrop = 4.0f;

constexpr float kRollingRadius = 0.5f;
constexpr float kRollingSpeed  = 3.0f;
constexpr float kRollingStart  = -9.0f;

unique<Collider> MakeBox( const Vec3& size )
{
	return new_unique<BoxCollider>( size * Scalar( 0.5f ) );
}

RigidTransform MakePlace( float x, float y, float z = 0.0f )
{
	return RigidTransform( Vec3( x, y, z ), Quat::V_Identity );
}

// Note: A table, an L, a dumbbell, a hammer with its weight in the head, and a box
unique<Collider> MakeCompound( int shape )
{
	unique<CompoundCollider> compound = new_unique<CompoundCollider>();
	switch( shape % 5 )
	{
	case 0:
		compound->AddShape( MakeBox( Vec3( 0.8f, 0.1f, 0.6f ) ), MakePlace( 0.0f, 0.25f ) );
		for( int i = 0; i < 4; ++i )
		{
			compound->AddShape( MakeBox( Vec3( 0.1f, 0.5f, 0.1f ) ), MakePlace( i % 2 == 0 ? -0.35f : 0.35f, -0.05f, i < 2 ? -0.25f : 0.25f ) );
		}
		break;
	case 1:
		compound->AddShape( MakeBox( Vec3( 0.8f, 0.25f, 0.3f ) ), MakePlace( 0.0f, -0.25f ) );
		compound->AddShape( MakeBox( Vec3( 0.25f, 0.5f, 0.3f ) ), MakePlace( -0.275f, 0.125f ) );
		break;
	case 2:
		compound->AddShape( new_unique<SphereCollider>( 0.2f ), MakePlace( 0.0f, -0.35f ) );
		compound->AddShape( new_unique<CylinderCollider>( 0.07f, 0.35f ) );
		compound->AddShape( new_unique<SphereCollider>( 0.2f ), MakePlace( 0.0f, 0.35f ) );
		break;
	case 3:
		compound->AddShape( new_unique<CylinderCollider>( 0.06f, 0.4f ), RigidTransform::V_Identity, 0.3f );
		compound->AddShape( MakeBox( Vec3( 0.5f, 0.25f, 0.25f ) ), MakePlace( 0.0f, 0.45f ), 4.0f );
		break;
	default:
		return MakeBox( Vec3( 0.6f, 0.5f, 0.5f ) );
	}
	return compound;
}
} // namespace

SolverScene::SolverScene()
{
	Build();
}

SolverScene::~SolverScene()
{
	Clear();
}

const char* SolverScene::GetDescription() const
{
	return "The solver pushes at each contact point just enough to stop the bodies from getting closer, one point after "
	       "another, over a few substeps that each start from the impulses of the last.";
}

void SolverScene::Build()
{
	Clear();
	AddObject( MakeBox( Vec3( 20.0f, 1.0f, 20.0f ) ), RigidTransform( Vec3( 0.0f, kFloorHeight - 0.5f, 0.0f ), Quat::V_Identity ), BodyType::Static );
	switch( m_Setup )
	{
	case Setup::Stack:
		AddTower( 0.0f, m_StackHeight, 0.0f );
		break;
	case Setup::Towers:
		AddTower( -4.0f, 4, m_TowerSpeed );
		AddTower( 0.0f, 4, 0.0f );
		AddTower( 0.8f, 4, 0.0f );
		break;
	case Setup::Pile:
		AddWalls();
		AddShapes( m_PileCount, kFloorHeight + 1.0f, Shapes::Simple );
		break;
	case Setup::Hulls:
		AddWalls();
		AddShapes( m_PileCount, kFloorHeight + 1.0f, Shapes::Models );
		break;
	case Setup::Bounce:
		// Note: The bouncier of two counts, so the floor doesn't bounce
		m_Objects[0]->collider->SetRestitution( 0.0f );
		for( int i = 0; i <= 5; ++i )
		{
			unique<Collider> ball = MakeLabCollider( ColliderType::Sphere, Vec3::V_One * Scalar( 0.7f ) );
			const Vec3       place( ( static_cast<float>( i ) - 2.5f ) * 1.5f, kFloorHeight + kBounceDrop + ball->GetRadius(), 0.0f );
			AddObject( std::move( ball ), RigidTransform( place, Quat::V_Identity ) ).collider->SetRestitution( static_cast<float>( i ) * 0.2f );
		}
		break;
	case Setup::Slope: {
		constexpr int kCount   = 5;
		const Quat    rotation = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 25.0f ) );
		Object&       slope    = AddObject( MakeBox( Vec3( 12.0f, 0.4f, 8.0f ) ), RigidTransform( Vec3::V_Zero, rotation ), BodyType::Static );
		slope.collider->SetFriction( 1.0f );

		// Note: Two colliders use the square root of both frictions multiplied, so against the slope it is just friction
		for( int i = 0; i < kCount; ++i )
		{
			const Vec3  place( 4.0f, 0.5f, ( static_cast<float>( i ) - 2.0f ) * 1.5f );
			Object&     box      = AddObject( MakeBox( Vec3( 1.0f, 0.6f, 1.0f ) ), RigidTransform( rotation.Rotate( place ), rotation ) );
			const float friction = static_cast<float>( i ) * 0.2f;
			box.collider->SetFriction( friction * friction );
		}
		break;
	}
	case Setup::Cylinders:
		BuildCylinders();
		break;
	case Setup::Mesh:
		BuildMesh();
		AddShapes( m_PileCount, 2.5f, Shapes::Simple );
		break;
	case Setup::Compounds:
		BuildMesh();
		AddShapes( m_PileCount, 2.5f, Shapes::Compounds );
		break;
	case Setup::Locked:
		BuildLocked();
		break;
	case Setup::Rolling:
		BuildRolling();
		break;
	case Setup::Count:
		break;
	}
}

void SolverScene::AddTower( float x, int count, float speed )
{
	constexpr float kSize = 0.8f;
	for( int i = 0; i < count; ++i )
	{
		const Vec3 place( x, kFloorHeight + ( static_cast<float>( i ) + 0.5f ) * kSize, 0.0f );
		AddObject( MakeBox( Vec3( kSize, kSize, kSize ) ), RigidTransform( place, Quat::V_Identity ) ).body.SetLinearVelocity( Vec3( speed, 0.0f, 0.0f ) );
	}
}

void SolverScene::AddWalls()
{
	constexpr float kDistance = 5.0f;
	constexpr float kHeight   = 1.2f;
	constexpr float kWidth    = 0.4f;
	constexpr float kLength   = 2.0f * kDistance + kWidth;
	constexpr float kMiddle   = kFloorHeight + kHeight * 0.5f;
	for( u32 i = 0; i < 2; ++i )
	{
		const float side = i == 0 ? -kDistance : kDistance;
		AddObject( MakeBox( Vec3( kWidth, kHeight, kLength ) ), RigidTransform( Vec3( side, kMiddle, 0.0f ), Quat::V_Identity ), BodyType::Static );
		AddObject( MakeBox( Vec3( kLength, kHeight, kWidth ) ), RigidTransform( Vec3( 0.0f, kMiddle, side ), Quat::V_Identity ), BodyType::Static );
	}
}

void SolverScene::BuildMesh()
{
	const ModelData& model = GetLabModel( LabModel::Suzanne );
	m_MeshPoints           = GetLabModelPoints( model, MakeTranslation( Vec3( 0.0f, -1.0f, 0.0f ) ) * MakeScale( Vec3( 2.5f, 2.5f, 2.5f ) ) );

	AddObject( new_unique<MeshCollider>( new_shared<CollisionMesh>( m_MeshPoints, model.indices ) ), RigidTransform(), BodyType::Static );
}

void SolverScene::BuildCylinders()
{
	constexpr float kAside      = 4.0f;
	constexpr int   kStackCount = 6;

	const auto addCylinder = [&]( float radius, float halfHeight, const Vec3& place, const Quat& rotation ) {
		AddObject( new_unique<CylinderCollider>( radius, halfHeight ), RigidTransform( place, rotation ) );
	};
	const Quat lying = GetQuatFromEuler( Vec3( 90.0f, 0.0f, 0.0f ) );
	addCylinder( 0.5f, 0.7f, Vec3( 3.0f, kFloorHeight + 0.7f, kAside ), Quat::V_Identity );
	addCylinder( 0.5f, 0.7f, Vec3( 0.0f, kFloorHeight + 0.5f, kAside ), lying );
	for( int i = 0; i < kStackCount; ++i )
	{
		addCylinder( 0.5f, 0.3f, Vec3( -3.0f, kFloorHeight + 0.3f + static_cast<float>( i ) * 0.6f, kAside ), Quat::V_Identity );
	}

	const Vec3 size( 8.0f, 0.4f, 7.0f );
	const Vec3 center( 5.0f, kFloorHeight + 1.0f, -2.0f );
	const Quat slope = GetQuatFromEuler( Vec3( 0.0f, 0.0f, 15.0f ) );
	AddObject( MakeBox( size ), RigidTransform( center, slope ), BodyType::Static );
	for( int i = 0; i < 3; ++i )
	{
		const float radius = 0.25f + static_cast<float>( i ) * 0.2f;
		addCylinder( radius, 0.8f, center + slope.Rotate( Vec3( 3.0f, size.y * 0.5f + radius, ( static_cast<float>( i ) - 1.0f ) * 2.2f ) ), slope * lying );
	}
}

void SolverScene::BuildLocked()
{
	constexpr float kRadius     = 0.35f;
	constexpr float kHalfHeight = 0.55f;
	constexpr float kBallRadius = 0.3f;
	constexpr float kSpacing    = 2.0f;

	// Note: A pair each with everything locked, with only Y free and with nothing locked, one straight and one leaning aside
	for( int i = 0; i < 6; ++i )
	{
		const bool       bLeans  = i % 2 == 1;
		const float      aside   = ( static_cast<float>( i ) - 2.5f ) * kSpacing;
		const Quat       lean    = GetQuatFromEuler( Vec3( bLeans ? 30.0f : 0.0f, 0.0f, 0.0f ) );
		unique<Collider> capsule = new_unique<CapsuleCollider>( kRadius, kHalfHeight );
		const float      height  = kFloorHeight + kRadius + kHalfHeight * lean.Rotate( Vec3::V_Up ).y;
		Object&          object  = AddObject( std::move( capsule ), RigidTransform( Vec3( 0.0f, height, aside ), lean ) );
		object.body.SetLockedRotation( i < 4, i < 2, i < 4 );

		// Note: At its upper end, so it turns whatever can
		const Vec3 target = object.body.GetCentroid() + lean.Rotate( Vec3( 0.0f, kHalfHeight, 0.0f ) );
		Object&    ball   = AddObject( new_unique<SphereCollider>( kBallRadius ), RigidTransform( target - Vec3( 5.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
		ball.body.SetLinearVelocity( Vec3( 8.0f, 2.0f, 0.0f ) );
	}
}

void SolverScene::BuildRolling()
{
	// Note: The largest of two counts, so the floor has none
	m_Objects[0]->collider->SetRollingFriction( 0.0f );

	constexpr float kFrictions[] = { 0.0f, 0.02f, 0.03f, 0.05f, 0.1f };
	for( int i = 0; i < 5; ++i )
	{
		const Vec3 place( kRollingStart, kFloorHeight + kRollingRadius, ( static_cast<float>( i ) - 2.5f ) * 1.5f );
		Object&    ball = AddObject( new_unique<SphereCollider>( kRollingRadius ), RigidTransform( place, Quat::V_Identity ) );
		ball.collider->SetRollingFriction( kFrictions[i] );
		ball.body.SetLinearVelocity( Vec3( kRollingSpeed, 0.0f, 0.0f ) );
		ball.body.SetAngularVelocity( Vec3( 0.0f, 0.0f, -kRollingSpeed / kRollingRadius ) );
	}

	// Note: Spinning in place, one that goes on and one that stops
	for( int i = 0; i < 2; ++i )
	{
		const Vec3 place( static_cast<float>( i ) * 2.0f, kFloorHeight + kRollingRadius, 5.0f );
		Object&    ball = AddObject( new_unique<SphereCollider>( kRollingRadius ), RigidTransform( place, Quat::V_Identity ) );
		ball.collider->SetRollingFriction( i == 0 ? 0.0f : 0.01f );
		ball.body.SetAngularVelocity( Vec3( 0.0f, 10.0f, 0.0f ) );
	}
}

void SolverScene::DrawRollingEnds() const
{
	for( const unique<Object>& object : m_Objects )
	{
		const float friction = object->collider->GetRollingFriction();
		const float aside    = object->body.GetCentroid().z;
		if( friction == 0.0f || aside > 4.0f )
			continue;

		// Note: Where the energy of a solid ball that rolls is spent
		const float distance = 0.7f * kRollingSpeed * kRollingSpeed * kRollingRadius / ( friction * m_World.GetGravity().Length() );
		const Vec3  middle( kRollingStart + distance, kFloorHeight, aside );
		debugDraw::DrawLine( middle - Vec3( 0.0f, 0.0f, 0.5f ), middle + Vec3( 0.0f, 0.0f, 0.5f ), Color::V_Yellow );
	}
}

void SolverScene::AddShapes( int count, float height, Shapes shapes )
{
	constexpr int   kAcross  = 4;
	constexpr float kSpacing = 1.1f;

	constexpr ColliderType kTypes[]  = { ColliderType::Sphere, ColliderType::Box, ColliderType::Capsule, ColliderType::Cylinder };
	constexpr LabModel     kModels[] = { LabModel::Teapot, LabModel::Suzanne, LabModel::Bunny, LabModel::Dragon };

	std::mt19937                          random( 1 );
	std::uniform_real_distribution<float> unit( -1.0f, 1.0f );
	for( int i = 0; i < count; ++i )
	{
		const Vec3 place( static_cast<float>( i % kAcross ) - 1.5f, static_cast<float>( i / ( kAcross * kAcross ) ), static_cast<float>( i / kAcross % kAcross ) - 1.5f );
		const Vec3 euler = Vec3( unit( random ), unit( random ), unit( random ) ) * Scalar( 180.0f );

		const Vec3       scale = Vec3::V_One * Scalar( 0.6f );
		unique<Collider> collider;
		switch( shapes )
		{
		case Shapes::Simple:
			collider = MakeLabCollider( kTypes[( i + i / kAcross ) % 4], scale );
			break;
		case Shapes::Models:
			collider = MakeLabCompound( kModels[i % 4], scale, m_bInShapes );
			break;
		case Shapes::Compounds:
			collider = MakeCompound( i );
			break;
		}
		AddObject( std::move( collider ), RigidTransform( Vec3( 0.0f, height, 0.0f ) + place * Scalar( kSpacing ), GetQuatFromEuler( euler ) ) );
	}
}

SolverScene::Object& SolverScene::AddObject( unique<Collider> collider, const RigidTransform& pose, BodyType type )
{
	Object& object  = *m_Objects.emplace_back( new_unique<Object>() );
	object.collider = std::move( collider );
	object.collider->SetFriction( m_Friction );
	object.collider->SetRestitution( m_Restitution );
	object.collider->SetRollingFriction( m_RollingFriction );
	object.collider->SetBody( &object.body );
	object.body.SetType( type );
	object.body.Place( pose );
	if( type == BodyType::Dynamic )
	{
		object.body.SetMassProperties( 1.0f, object.collider->GetMassProperties() );
	}
	m_World.AddBody( &object.body );
	m_World.AddCollider( object.collider.get() );
	return object;
}

void SolverScene::ThrowBall()
{
	constexpr float kMass = 5.0f;

	Object& ball = AddObject( MakeLabCollider( ColliderType::Sphere ), RigidTransform( Vec3( -8.0f, 0.0f, 0.0f ), Quat::V_Identity ) );
	ball.body.SetMassProperties( kMass, ball.collider->GetMassProperties() );
	ball.body.SetLinearVelocity( Vec3( 15.0f, 2.0f, 0.0f ) );
}

void SolverScene::OnClicked( const Ray& ray )
{
	constexpr float kReach = 1000.0f;

	QueryHit hit;
	if( m_World.Raycast( ray, kReach, hit ) )
	{
		hit.collider->GetBody()->ApplyImpulseAt( ray.direction * Scalar( m_Push ), hit.point );
	}
}

void SolverScene::Clear()
{
	for( const unique<Object>& object : m_Objects )
	{
		m_World.RemoveCollider( object->collider.get() );
		m_World.RemoveBody( &object->body );
	}
	m_Objects.clear();
	m_MeshPoints.clear();
	m_World.Reset();
}

void SolverScene::Update()
{
	if( !ImGui::GetIO().WantCaptureKeyboard && ImGui::IsKeyPressed( ImGuiKey_R, false ) )
	{
		Build();
	}

	if( !m_bPaused )
	{
		const auto start = std::chrono::steady_clock::now();
		m_World.SetSolverSettings( m_SolverSettings );
		m_World.Update( m_World.GetStepTime() );
		m_StepTime = std::chrono::duration<float, std::milli>( std::chrono::steady_clock::now() - start ).count();
	}

	if( !m_MeshPoints.empty() )
	{
		DrawLabModel( GetLabModel( LabModel::Suzanne ), m_MeshPoints, Color::V_Gray );
	}
	for( const unique<Object>& object : m_Objects )
	{
		DrawLabCollider( *object->collider, object->body.GetType() == BodyType::Static ? Color::V_Gray : Color::V_LightBlue );
		if( m_bShowCentroids && object->body.GetType() != BodyType::Static )
		{
			DrawLabPoint( object->body.GetCentroid(), Color::V_Orange );
		}
	}
	if( m_Setup == Setup::Bounce )
	{
		// Note: Where the bottom of each ball should reach after its first bounce
		for( const unique<Object>& object : m_Objects )
		{
			if( object->body.GetType() == BodyType::Static )
				continue;

			const float restitution = object->collider->GetRestitution();
			const Vec3  middle( object->body.GetCentroid().x, kFloorHeight + kBounceDrop * restitution * restitution, 0.0f );
			debugDraw::DrawLine( middle - Vec3( 0.5f, 0.0f, 0.0f ), middle + Vec3( 0.5f, 0.0f, 0.0f ), Color::V_Yellow );
		}
	}
	if( m_Setup == Setup::Rolling )
	{
		DrawRollingEnds();
	}
	DrawPhysicsWorld( App::GetEditor()->GetDebugDraw(), m_World, m_DrawSettings );
}

void SolverScene::DrawWindow()
{
	static const char* const kSetupNames[]    = { "Stack", "Tower hit", "Pile", "Models' hulls", "Bounces", "Friction on a slope", "Cylinders", "Shapes over a mesh", "Compounds", "Locked rotation", "Rolling friction" };
	static const char* const kSetupComments[] = {
	    "Each box carries all the ones above it. Up to about 15 stay still, and 20 sway until they fall. Without starting "
	    "from the last impulses even 10 fall.",
	    "A tower thrown at two others. The push goes through the near one to the far one. Without restitution they move on "
	    "together, and with more the far one takes most of the speed.",
	    "Many contacts at once, inside four walls. Boxes come to rest, and round shapes roll until something stops them or "
	    "their rolling friction does.",
	    "The colliders of the teapot, Suzanne, the bunny and the dragon, hulls of about 32 corners that touch with GJK and EPA. Most "
	    "roll a bit until they find a face to rest on.",
	    "Six balls with a restitution from 0 to 1. Each should come back up to its restitution squared times the drop, the "
	    "yellow lines. They end a bit under, as a hit is found once the ball is already inside the floor.",
	    "Five boxes whose friction against the slope goes from 0 to 0.8. It holds a box from the tangent of its angle, 0.47 "
	    "for these 25 degrees, so the first three slide, the one with the least the fastest, and the last two stay.",
	    "One standing, one lying and a stack, which all stay still. The three on the slope go at the same speed whatever their "
	    "size, two thirds of what they would without friction, and go on straight over the floor.",
	    "Shapes falling over a mesh that never moves. They touch its triangles, with a contact for each direction they are "
	    "touched from.",
	    "Tables, Ls, dumbbells and hammers made of several shapes, and boxes, falling on each other and over a mesh. Nothing touches "
	    "the gaps between their shapes, and a hammer turns around its head, where its weight is.",
	    "The same ball hits the top of six capsules, in pairs of a straight and a leaning one. The first pair can't turn, the second "
	    "only around Y, and the last one falls. What can't turn slides as far as the hit and its friction take it.",
	    "Five balls that roll at the same speed, with a rolling friction from 0 to 10 cm. Each stops at its yellow line, and the one "
	    "without any never does. Beside them two spin in place, and only the one with 1 cm stops.",
	};

	int setup = static_cast<int>( m_Setup );
	if( ImGui::Combo( "Setup", &setup, kSetupNames, static_cast<int>( Setup::Count ) ) )
	{
		m_Setup = static_cast<Setup>( setup );
		Build();
	}
	ImGui::TextWrapped( "%s", kSetupComments[static_cast<int>( m_Setup )] );

	// Note: Once the slider is let go, as starting again on every change while dragging never lets it run
	bool bStartAgain = false;
	if( m_Setup == Setup::Stack )
	{
		ImGui::SliderInt( "Boxes", &m_StackHeight, 1, 20 );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
	}
	else if( m_Setup == Setup::Towers )
	{
		ImGui::SliderFloat( "Speed", &m_TowerSpeed, 0.0f, 20.0f, "%.1f" );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
	}
	else if( m_Setup == Setup::Pile || m_Setup == Setup::Hulls || m_Setup == Setup::Mesh || m_Setup == Setup::Compounds )
	{
		ImGui::SliderInt( "Bodies", &m_PileCount, 1, 400 );
		bStartAgain = ImGui::IsItemDeactivatedAfterEdit();
		if( m_Setup == Setup::Hulls )
		{
			bStartAgain |= ImGui::Checkbox( "In several shapes", &m_bInShapes );
			ImGui::SetItemTooltip( "The teapot, Suzanne and the bunny cut in several hulls, closer to the model. The dragon has one" );
		}
	}

	// Note: These change the bodies as they are. The slope and the bounces set their own
	if( m_Setup != Setup::Slope && m_Setup != Setup::Bounce && ImGui::SliderFloat( "Friction", &m_Friction, 0.0f, 1.0f, "%.2f" ) )
	{
		for( const unique<Object>& object : m_Objects )
		{
			object->collider->SetFriction( m_Friction );
		}
	}
	if( m_Setup != Setup::Bounce && ImGui::SliderFloat( "Restitution", &m_Restitution, 0.0f, 1.0f, "%.2f" ) )
	{
		for( const unique<Object>& object : m_Objects )
		{
			object->collider->SetRestitution( m_Restitution );
		}
	}
	if( m_Setup != Setup::Rolling && ImGui::SliderFloat( "Rolling friction", &m_RollingFriction, 0.0f, 0.1f, "%.3f m" ) )
	{
		for( const unique<Object>& object : m_Objects )
		{
			object->collider->SetRollingFriction( m_RollingFriction );
		}
	}

	if( ImGui::Button( "Start again (R)" ) || bStartAgain )
	{
		Build();
	}
	if( m_Setup == Setup::Stack || m_Setup == Setup::Pile || m_Setup == Setup::Hulls )
	{
		ImGui::SameLine();
		if( ImGui::Button( "Throw a ball" ) )
		{
			ThrowBall();
		}
	}

	ImGui::SliderFloat( "Push", &m_Push, 0.0f, 20.0f, "%.1f kg m/s" );
	ImGui::TextWrapped( "Click a body to push it that hard where the click lands." );

	ImGui::SeparatorText( "Solver" );
	int substeps = static_cast<int>( m_SolverSettings.substeps );
	if( ImGui::SliderInt( "Substeps", &substeps, 1, 16, "%d", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_SolverSettings.substeps = static_cast<u32>( substeps );
	}
	int pushIterations = static_cast<int>( m_SolverSettings.pushIterations );
	if( ImGui::SliderInt( "Push iterations", &pushIterations, 1, 8, "%d", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_SolverSettings.pushIterations = static_cast<u32>( pushIterations );
	}
	int relaxIterations = static_cast<int>( m_SolverSettings.relaxIterations );
	if( ImGui::SliderInt( "Relax iterations", &relaxIterations, 1, 8, "%d", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_SolverSettings.relaxIterations = static_cast<u32>( relaxIterations );
	}
	ImGui::Checkbox( "Start from the last impulses", &m_SolverSettings.bWarmStart );

	ImGui::Separator();
	ImGui::Checkbox( "Paused", &m_bPaused );
	ImGui::SameLine();
	ImGui::Checkbox( "Show contacts", &m_DrawSettings.bContacts );
	ImGui::SameLine();
	ImGui::Checkbox( "Show trees", &m_DrawSettings.bTrees );
	ImGui::Checkbox( "Show centroids", &m_bShowCentroids );
	const std::vector<Contact>& contacts      = m_World.GetContacts();
	const u64                   touchingCount = std::count_if( contacts.begin(), contacts.end(), []( const Contact& contact ) { return contact.manifold.IsTouching(); } );
	ImGui::Text( "%llu contacts, %llu touching", contacts.size(), touchingCount );
	ImGui::Text( "Step %.3f ms", m_StepTime );
}
