#include "animationScene.h"

#include <app/app.h>
#include <app/components/animationComponent.h>
#include <app/components/modelComponent.h>
#include <app/scene/level.h>
#include <core/editor/debugDraw.h>
#include <core/utils/color.h>

#include <math.h>

void AnimationScene::AddFloor()
{
	Entity& floor = Keep( *App::GetSession().GetCurrentLevel()->CreateEntity( "Floor" ) );
	floor.SetScale( Vec3( kFloorSize, 1.0f, kFloorSize ) );
	const shared<ModelComponent> model = floor.AddComponent<ModelComponent>();
	model->SetModel( "plane" );
	model->SetMaterialOverride( "lab_static" );
}

AnimationComponent* AnimationScene::AddHumanoid( const char* name, const Vec3& position )
{
	Entity& humanoid = Keep( *App::GetSession().GetCurrentLevel()->CreateEntity( name ) );
	humanoid.SetPosition( position );
	humanoid.AddComponent<ModelComponent>()->SetModel( "humanoid" );
	return humanoid.AddComponent<AnimationComponent>().get();
}

void AnimationScene::DrawFloorLines( float spacing, float distance )
{
	constexpr float kHalfWidth = 0.02f;
	constexpr float kHeight    = 0.002f;
	constexpr float kHalfFloor = kFloorSize * 0.5f;
	const Color     color      = Color::V_Black.WithAlpha( 0.35f );

	for( float z = -kHalfFloor + fmodf( distance, spacing ); z < kHalfFloor - kHalfWidth; z += spacing )
	{
		const Vec3 a( -kHalfFloor, kHeight, z - kHalfWidth );
		const Vec3 b( kHalfFloor, kHeight, z - kHalfWidth );
		const Vec3 c( kHalfFloor, kHeight, z + kHalfWidth );
		const Vec3 d( -kHalfFloor, kHeight, z + kHalfWidth );
		debugDraw::DrawTriangle( a, c, b, color );
		debugDraw::DrawTriangle( a, d, c, color );
	}
}
