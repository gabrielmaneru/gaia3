#include "clipsScene.h"

#include <app/app.h>
#include <app/components/animationComponent.h>
#include <app/components/modelComponent.h>
#include <app/scene/level.h>
#include <core/editor/debugDraw.h>
#include <core/gfx/framebuffer.h>
#include <core/gfx/model.h>
#include <core/gfx/renderer/renderer.h>
#include <core/math/geometry/closestPoint.h>
#include <core/math/geometry/raycast.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>
#include <core/model/skeleton.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <math.h>
#include <string_view>

namespace
{
constexpr float kFloorSize = 20.0f;

// Note: The speed that the feet of each clip are made for, in m/s
float GetGroundSpeed( std::string_view clip )
{
	if( clip == "walk" )
		return 1.4f;
	if( clip == "run" )
		return 4.0f;

	return 0.0f;
}

// Note: Returns false while the mouse is over a window
bool MakeMouseRay( Ray& outRay )
{
	const RenderCamera* camera = App::GetRenderer().GetCamera();
	const ImGuiIO&      io     = ImGui::GetIO();
	if( camera == nullptr || io.WantCaptureMouse )
		return false;

	const rect     target         = App::GetRenderer().GetRenderTarget().GetSize();
	const Matrix44 viewProjection = camera->GetProjectionMatrix( target ) * camera->GetViewMatrix();
	return MakeScreenRay( viewProjection, Vec2( io.MousePos.x, io.MousePos.y ), Vec2( io.DisplaySize.x, io.DisplaySize.y ), outRay );
}

// Note: Like a stretched diamond, with its widest part near the start
void DrawBoneShape( const Segment& segment, const Color& color )
{
	constexpr float kWidestAt  = 0.2f;
	constexpr float kWidth     = 0.1f;
	constexpr float kFillAlpha = 0.3f;

	const Vec3  along  = NormalizeSafe( segment.b - segment.a, Vec3::V_Up );
	const Vec3  side   = NormalizeSafe( Cross( along, fabsf( along.x ) < 0.9f ? Vec3::V_Right : Vec3::V_Up ), Vec3::V_Back );
	const Vec3  other  = Cross( along, side );
	const Vec3  middle = segment.GetPoint( kWidestAt );
	const float width  = segment.GetLength() * kWidth;

	const Vec3 corners[] = { middle + side * Scalar( width ), middle + other * Scalar( width ), middle - side * Scalar( width ), middle - other * Scalar( width ) };
	for( int i = 0; i < 4; ++i )
	{
		const Vec3& corner = corners[i];
		const Vec3& next   = corners[( i + 1 ) % 4];
		for( const Vec3& end : { segment.a, segment.b } )
		{
			debugDraw::DrawTriangle( end, corner, next, color.WithAlpha( kFillAlpha ), false );
			debugDraw::DrawLine( end, corner, color, false );
		}
		debugDraw::DrawLine( corner, next, color, false );
	}
}
} // namespace

ClipsScene::ClipsScene()
{
	LabSetup& clips     = AddSetup( "Clips", "The floor goes back at the speed of the clip, so a foot that slides is easy to see." );
	clips.view.target   = Vec3( 0.0f, 0.85f, 0.0f );
	clips.view.distance = 3.0f;
	clips.view.yaw      = 130.0f;
	clips.view.pitch    = -12.0f;
	clips.shadowSize    = 8.0f;
	SetHelp( "A clip moves the bones but not the entity, so the humanoid stays in place. The walk is made for 1.4 m/s and the run for 4 m/s." );
}

void ClipsScene::Build()
{
	Clear();
	Level& level = *App::GetSession().GetCurrentLevel();

	Entity& floor = Keep( *level.CreateEntity( "Floor" ) );
	floor.SetScale( Vec3( kFloorSize, 1.0f, kFloorSize ) );
	const shared<ModelComponent> floorModel = floor.AddComponent<ModelComponent>();
	floorModel->SetModel( "plane" );
	floorModel->SetMaterialOverride( "lab_static" );

	m_Humanoid = &Keep( *level.CreateEntity( "Humanoid" ) );
	m_Humanoid->AddComponent<ModelComponent>()->SetModel( "humanoid" );
	m_Animation = m_Humanoid->AddComponent<AnimationComponent>().get();
	m_Animation->SetAnimation( m_Clip );
	m_Animation->SetLoopAnimation( m_bLoop );
	m_Animation->SetAnimationSpeed( m_Speed );

	// Note: Shows its first pose also while it is paused
	m_Animation->SetAnimationTime( 0.0 );
}

void ClipsScene::Clear()
{
	EntityScene::Clear();
	m_Humanoid  = nullptr;
	m_Animation = nullptr;
}

void ClipsScene::Update()
{
	DrawFloorLines();
	if( ShowsDetails() )
	{
		DrawBones();
	}
}

void ClipsScene::DrawFloorLines() const
{
	constexpr float kSpacing   = 0.5f;
	constexpr float kHalfWidth = 0.02f;
	constexpr float kHeight    = 0.002f;
	constexpr float kHalfFloor = kFloorSize * 0.5f;
	const Color     color      = Color::V_Black.WithAlpha( 0.35f );

	// Note: In one clip the floor moves by a whole number of lines, so it doesn't jump when the clip starts again
	const float speed    = GetGroundSpeed( m_Clip );
	const float stride   = speed * static_cast<float>( GetClipLength() );
	const float spacing  = stride > 0.0f ? stride / Max( roundf( stride / kSpacing ), 1.0f ) : kSpacing;
	const float distance = fmodf( speed * static_cast<float>( m_Animation->GetAnimationTime() ), spacing );
	for( float z = -kHalfFloor + distance; z < kHalfFloor - kHalfWidth; z += spacing )
	{
		const Vec3 a( -kHalfFloor, kHeight, z - kHalfWidth );
		const Vec3 b( kHalfFloor, kHeight, z - kHalfWidth );
		const Vec3 c( kHalfFloor, kHeight, z + kHalfWidth );
		const Vec3 d( -kHalfFloor, kHeight, z + kHalfWidth );
		debugDraw::DrawTriangle( a, c, b, color );
		debugDraw::DrawTriangle( a, d, c, color );
	}
}

void ClipsScene::DrawBones() const
{
	constexpr float kReach  = 100.0f;
	constexpr float kNearby = 0.12f;

	const std::vector<BoneShape> shapes  = GetBoneShapes();
	u32                          hovered = BoneData::kNoParent;
	Ray                          ray;
	if( MakeMouseRay( ray ) )
	{
		const Segment sight( ray.origin, ray.origin + ray.direction * Scalar( kReach ) );
		float         nearest = kNearby;
		for( const BoneShape& shape : shapes )
		{
			Vec3 onSight;
			Vec3 onBone;
			GetClosestPoints( sight, shape.segment, onSight, onBone );
			const float distance = onSight.Distance( onBone );
			if( distance < nearest )
			{
				nearest = distance;
				hovered = shape.bone;
			}
		}
	}

	for( const BoneShape& shape : shapes )
	{
		DrawBoneShape( shape.segment, shape.bone == hovered ? Color::V_Orange : Color::V_White );
	}
	if( hovered != BoneData::kNoParent )
	{
		ImGui::SetTooltip( "%s", m_Humanoid->GetSkeleton()->GetData()->bones[hovered].name.c_str() );
	}
}

std::vector<ClipsScene::BoneShape> ClipsScene::GetBoneShapes() const
{
	constexpr float kEndLength = 0.1f;

	std::vector<BoneShape> shapes;
	const Skeleton*        skeleton = m_Humanoid->GetSkeleton();
	if( skeleton == nullptr || skeleton->IsEmpty() )
		return shapes;

	// Note: The humanoid is at the origin without a turn, so the places in the model are also the ones in the world
	const std::vector<BoneData>& bones    = skeleton->GetData()->bones;
	auto                         getPlace = [skeleton]( u32 bone ) { return TransformPoint( skeleton->GetObjectMatrix( bone ), Vec3::V_Zero ); };
	std::vector<bool>            bHasChild( bones.size(), false );
	for( u32 bone = 0; bone < bones.size(); ++bone )
	{
		const u32 parent = bones[bone].parent;
		if( parent != BoneData::kNoParent )
		{
			bHasChild[parent] = true;
			shapes.push_back( { parent, Segment( getPlace( parent ), getPlace( bone ) ) } );
		}
	}

	// Note: The last bones go on in the direction of their parent, and those without a parent or children, like the mesh, aren't shown
	for( u32 bone = 0; bone < bones.size(); ++bone )
	{
		const u32 parent = bones[bone].parent;
		if( !bHasChild[bone] && parent != BoneData::kNoParent )
		{
			const Vec3 place = getPlace( bone );
			const Vec3 along = NormalizeSafe( place - getPlace( parent ), Vec3::V_Up );
			shapes.push_back( { bone, Segment( place, place + along * Scalar( kEndLength ) ) } );
		}
	}
	return shapes;
}

const Model* ClipsScene::GetModel() const
{
	return m_Humanoid->GetComponent<ModelComponent>()->GetModel();
}

double ClipsScene::GetClipLength() const
{
	const Model*         model = GetModel();
	const AnimationClip* clip  = model != nullptr ? model->GetAnimationLib().FindClip( m_Clip ) : nullptr;
	return clip != nullptr ? clip->GetLength() : 0.0;
}

void ClipsScene::DrawWindow()
{
	const Model* model = GetModel();
	if( model == nullptr )
		return;

	for( const AnimationClip& clip : model->GetAnimationLib().clips )
	{
		if( ImGui::RadioButton( clip.name.c_str(), clip.name == m_Clip ) )
		{
			m_Clip = clip.name;
			m_Animation->SetAnimation( m_Clip );
			m_Animation->SetAnimationTime( 0.0 );
		}
		ImGui::SameLine();
	}
	ImGui::NewLine();

	float time = static_cast<float>( m_Animation->GetAnimationTime() );
	if( ImGui::SliderFloat( "Time", &time, 0.0f, static_cast<float>( GetClipLength() ), "%.2f s", ImGuiSliderFlags_AlwaysClamp ) )
	{
		m_Animation->SetAnimationTime( static_cast<double>( time ) );
	}
	if( ImGui::SliderFloat( "Speed", &m_Speed, -2.0f, 2.0f, "%.2f" ) )
	{
		m_Animation->SetAnimationSpeed( m_Speed );
	}
	ImGui::SetItemTooltip( "Below 0 it plays backwards" );
	if( ImGui::Checkbox( "Loop", &m_bLoop ) )
	{
		m_Animation->SetLoopAnimation( m_bLoop );
	}
	ImGui::SameLine();
	if( ImGui::Button( "Start again (F5)" ) )
	{
		StartAgain();
	}
	DrawPauseSettings();
}

void ClipsScene::DrawDetails()
{
	const Model* model = GetModel();
	if( model == nullptr )
		return;

	const double frameRate = model->GetAnimationLib().frameRate;
	ImGui::Text( "Frame %.1f of %.0f, at %.0f a second", m_Animation->GetAnimationTime() * frameRate, GetClipLength() * frameRate, frameRate );
	const float speed = GetGroundSpeed( m_Clip );
	if( speed > 0.0f )
	{
		ImGui::Text( "Its feet are made for %.1f m/s", speed );
	}
}
