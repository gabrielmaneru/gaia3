#include "animationScene.h"

#include <app/app.h>
#include <app/components/animationComponent.h>
#include <app/components/modelComponent.h>
#include <app/scene/level.h>
#include <core/editor/debugDraw.h>
#include <core/gfx/framebuffer.h>
#include <core/gfx/renderer/renderer.h>
#include <core/math/geometry/closestPoint.h>
#include <core/math/geometry/raycast.h>
#include <core/math/matrixTransforms.h>
#include <core/math/shapes/segment.h>
#include <core/math/vectorTransforms.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/skeleton.h>

#include <imgui.h>

#include <math.h>

namespace
{
// Note: A bone goes to each of its children, so it can have several
struct BoneShape
{
	u32     bone = 0;
	Segment segment;
};

// Note: The humanoid is at the origin without a turn, so the places in the model are also the ones in the world
std::vector<BoneShape> GetBoneShapes( const Entity& humanoid )
{
	constexpr float kEndLength = 0.1f;

	std::vector<BoneShape> shapes;
	const Skeleton*        skeleton = humanoid.GetSkeleton();
	if( skeleton == nullptr || skeleton->IsEmpty() )
		return shapes;

	const std::vector<BoneData>& bones      = skeleton->GetData()->bones;
	const auto                   getPlaceFn = [skeleton]( u32 bone ) { return TransformPoint( skeleton->GetObjectMatrix( bone ), Vec3::V_Zero ); };
	for( u32 bone = 0; bone < bones.size(); ++bone )
	{
		// Note: Those without a parent or children, like the mesh, aren't shown
		const u32 parent = bones[bone].parent;
		if( parent == BoneData::kNoParent )
			continue;

		const Vec3 place = getPlaceFn( bone );
		shapes.push_back( { parent, Segment( getPlaceFn( parent ), place ) } );

		// Note: The last bones go on in the direction of their parent
		if( bones[bone].end == bone + 1 )
		{
			const Vec3 along = NormalizeSafe( place - getPlaceFn( parent ), Vec3::V_Up );
			shapes.push_back( { bone, Segment( place, place + along * Scalar( kEndLength ) ) } );
		}
	}
	return shapes;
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

	AnimationComponent* animation = humanoid.AddComponent<AnimationComponent>().get();
	animation->SetClips( "humanoid" );
	return animation;
}

BlendSpace AnimationScene::MakeSpeedSpace()
{
	// Note: The walk also plays slower, as mixing it with standing from its own speed puts the feet into the ground
	BlendSpace space;
	space.points = { { "idle", 0.0f, 1.0f, false }, { "walk", 0.5f, 0.5f / 1.4f }, { "walk", 1.4f }, { "jog", 2.5f }, { "run", 4.0f } };
	return space;
}

std::vector<AnimationScene::FootPoint> AnimationScene::FindFootPoints()
{
	// Note: The model that is drawn doesn't keep which bone moves each vertex, so this reads the file again
	std::vector<FootPoint> points;
	ModelSource            source;
	if( !FbxFile::Import( GAIA3_ASSETS_PATH "characters/humanoid/humanoid.fbx", source ) )
		return points;

	for( const char* name : { "Foot.L", "Toes.L", "Foot.R", "Toes.R" } )
	{
		const u32      bone   = source.FindBone( name );
		const Matrix44 toBone = Inverse( source.GetBoneMatrix( bone ) );
		for( const ModelSource::Mesh& mesh : source.meshes )
		{
			for( size_t i = 0; i < mesh.geometry.weights.size(); ++i )
			{
				if( mesh.skin.bones[mesh.geometry.weights[i][0].bone].bone == bone )
				{
					points.push_back( { bone, TransformPoint( toBone, mesh.geometry.positions[i] ) } );
				}
			}
		}
	}
	return points;
}

void AnimationScene::DrawBones( const Entity& humanoid, const std::vector<Color>& colors )
{
	Ray       ray;
	const u32 hovered = MakeMouseRay( ray ) ? FindBone( humanoid, ray ) : BoneData::kNoParent;
	for( const BoneShape& shape : GetBoneShapes( humanoid ) )
	{
		const Color& color = shape.bone < colors.size() ? colors[shape.bone] : Color::V_White;
		DrawBoneShape( shape.segment, shape.bone == hovered ? Color::V_Orange : color );
	}
	if( hovered != BoneData::kNoParent )
	{
		ImGui::SetTooltip( "%s", humanoid.GetSkeleton()->GetData()->bones[hovered].name.c_str() );
	}
}

u32 AnimationScene::FindBone( const Entity& humanoid, const Ray& ray )
{
	constexpr float kReach  = 100.0f;
	constexpr float kNearby = 0.12f;

	const Segment sight( ray.origin, ray.origin + ray.direction * Scalar( kReach ) );
	float         nearest = kNearby;
	u32           found   = BoneData::kNoParent;
	for( const BoneShape& shape : GetBoneShapes( humanoid ) )
	{
		Vec3 onSight;
		Vec3 onBone;
		GetClosestPoints( sight, shape.segment, onSight, onBone );
		const float distance = onSight.Distance( onBone );
		if( distance < nearest )
		{
			nearest = distance;
			found   = shape.bone;
		}
	}
	return found;
}

void AnimationScene::DrawFloorLines( float spacing, float distance )
{
	DrawFloorStrip( 0.0f, kFloorSize, kFloorSize, spacing, distance );
}

void AnimationScene::DrawFloorStrip( float x, float width, float length, float spacing, float distance )
{
	constexpr float kHalfLine = 0.02f;
	constexpr float kHeight   = 0.002f;
	const Color     color     = Color::V_Black.WithAlpha( 0.35f );
	const float     left      = x - width * 0.5f;
	const float     right     = x + width * 0.5f;

	for( float z = -length * 0.5f + fmodf( distance, spacing ); z < length * 0.5f - kHalfLine; z += spacing )
	{
		const Vec3 a( left, kHeight, z - kHalfLine );
		const Vec3 b( right, kHeight, z - kHalfLine );
		const Vec3 c( right, kHeight, z + kHalfLine );
		const Vec3 d( left, kHeight, z + kHalfLine );
		debugDraw::DrawTriangle( a, c, b, color );
		debugDraw::DrawTriangle( a, d, c, color );
	}
}

u32 PackColor( const Color& color )
{
	return ImGui::ColorConvertFloat4ToU32( ImVec4( color.r, color.g, color.b, color.a ) );
}
