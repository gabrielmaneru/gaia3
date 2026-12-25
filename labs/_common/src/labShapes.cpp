#include "labShapes.h"

#include <app/app.h>
#include <core/editor/debugDraw.h>
#include <core/gfx/framebuffer.h>
#include <core/gfx/renderer/renderer.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/math/vectorTransforms.h>

#include <imgui.h>

#include <math.h>

namespace
{
// Note: The size of the square that shows a plane
constexpr float kPlaneSize = 1.5f;

// Note: The lit shapes are a bit smaller, as otherwise the lines would be on their faces
constexpr float kLitSize = 0.96f;

void AddTriangle( EditorDebugDraw& draw, const Matrix44& matrix )
{
	const Triangle triangle = MakeLabTriangle( matrix );
	draw.AddTriangle( triangle.a, triangle.b, triangle.c, Color::V_White );
}

void AddCylinder( EditorDebugDraw& draw, const Matrix44& matrix )
{
	// Note: It doesn't follow the scale of matrix, so it is made smaller here
	const Cylinder cylinder = MakeLabCylinder( matrix );
	const Vec3     center   = ( cylinder.segment.a + cylinder.segment.b ) * Scalar( 0.5f );
	const Vec3     half     = ( cylinder.segment.b - center ) * Scalar( kLitSize );
	draw.AddCylinder( Cylinder( Segment( center - half, center + half ), cylinder.radius * kLitSize ), GetScaledTransformFromMatrix44( matrix ).rotation, Color::V_White, true, true );
}

// Note: The triangles of the shape once matrix moves it
std::vector<EditorDebugDraw::Triangle> MakeTriangles( LabShape shape, const Matrix44& matrix )
{
	EditorDebugDraw draw;
	switch( shape )
	{
	case LabShape::Sphere:
		draw.AddSphere( MakeLabSphere( matrix ), GetScaledTransformFromMatrix44( matrix ).rotation, Color::V_White, true, true );
		break;
	case LabShape::AxisAlignedBox:
	case LabShape::OrientedBox:
		draw.AddOrientedBox( MakeLabOrientedBox( matrix ), Color::V_White, true, true );
		break;
	case LabShape::Capsule:
		draw.AddCapsule( MakeLabCapsule( matrix ), GetScaledTransformFromMatrix44( matrix ).rotation, Color::V_White, true, true );
		break;
	case LabShape::Triangle:
		AddTriangle( draw, matrix );
		break;

	case LabShape::Cylinder:
		AddCylinder( draw, matrix );
		break;

	case LabShape::Hull:
		draw.AddConvexHull( MakeLabConvexHull( matrix ), Matrix44(), Color::V_White, true, true );
		break;
	default:
		break;
	}
	return draw.GetTriangles( true );
}

// Note: As if light came from above
Color GetLitColor( const Vec3& a, const Vec3& b, const Vec3& c, const Color& color )
{
	const Vec3 light  = Normalize( Vec3( 0.3f, 1.0f, 0.5f ) );
	const Vec3 normal = NormalizeSafe( Cross( b - a, c - a ), Vec3::V_Up );
	return color * ( 0.35f + 0.65f * fabsf( normal.Dot( light ) ) );
}
} // namespace

const char* GetLabShapeName( LabShape shape )
{
	switch( shape )
	{
	case LabShape::Segment:
		return "Segment";
	case LabShape::Ray:
		return "Ray";
	case LabShape::Plane:
		return "Plane";
	case LabShape::Sphere:
		return "Sphere";
	case LabShape::AxisAlignedBox:
		return "Axis aligned box";
	case LabShape::OrientedBox:
		return "Oriented box";
	case LabShape::Capsule:
		return "Capsule";
	case LabShape::Triangle:
		return "Triangle";
	case LabShape::Frustum:
		return "Frustum";
	case LabShape::Cylinder:
		return "Cylinder";
	case LabShape::Hull:
		return "Convex hull";
	case LabShape::Count:
		break;
	}
	return "";
}

Segment MakeLabSegment( const Matrix44& matrix )
{
	return Segment( Vec3( -0.8f, 0.0f, 0.0f ), Vec3( 0.8f, 0.0f, 0.0f ) ).Transformed( matrix );
}

Ray MakeLabRay( const Matrix44& matrix )
{
	return Ray( Vec3::V_Zero, Vec3::V_Right ).Transformed( matrix );
}

Plane MakeLabPlane( const Matrix44& matrix )
{
	return Plane( Vec3::V_Up, 0.0f ).Transformed( matrix );
}

Sphere MakeLabSphere( const Matrix44& matrix )
{
	return Sphere( Vec3::V_Zero, 0.6f ).Transformed( matrix );
}

AxisAlignedBox MakeLabAxisAlignedBox( const Matrix44& matrix )
{
	return AxisAlignedBox( Vec3::V_Zero, Vec3( 0.6f, 0.4f, 0.3f ) ).Transformed( matrix );
}

OrientedBox MakeLabOrientedBox( const Matrix44& matrix )
{
	return OrientedBox( Vec3::V_Zero, Matrix33(), Vec3( 0.6f, 0.4f, 0.3f ) ).Transformed( matrix );
}

Capsule MakeLabCapsule( const Matrix44& matrix )
{
	return Capsule( Segment( Vec3( 0.0f, -0.5f, 0.0f ), Vec3( 0.0f, 0.5f, 0.0f ) ), 0.3f ).Transformed( matrix );
}

Triangle MakeLabTriangle( const Matrix44& matrix )
{
	return Triangle( Vec3( -0.7f, -0.5f, 0.0f ), Vec3( 0.7f, -0.5f, 0.0f ), Vec3( 0.0f, 0.7f, 0.0f ) ).Transformed( matrix );
}

Frustum MakeLabFrustum( const Matrix44& matrix )
{
	// Note: The eye is moved back, so the middle of the frustum is at the origin
	constexpr float kNear = 0.3f;
	constexpr float kFar  = 1.3f;
	const Vec3      eye( 0.0f, 0.0f, ( kNear + kFar ) * 0.5f );
	return Frustum( MakePerspective( ToRadians( 50.0f ), 1.5f, kNear, kFar ) ).Transformed( matrix * MakeTranslation( eye ) );
}

ConvexHull MakeLabConvexHull( const Matrix44& matrix )
{
	static const ConvexHull hull( std::vector<Vec3>{ Vec3( 0.6f, -0.2f, 0.1f ), Vec3( -0.5f, -0.4f, 0.3f ), Vec3( 0.1f, 0.6f, 0.0f ), Vec3( -0.2f, -0.3f, -0.55f ), Vec3( 0.3f, -0.55f, 0.35f ), Vec3( 0.45f, 0.25f, -0.4f ), Vec3( -0.6f, 0.25f, -0.1f ), Vec3( -0.1f, 0.2f, 0.5f ), Vec3( -0.3f, 0.5f, -0.3f ) } );
	return hull.Transformed( matrix );
}

Cylinder MakeLabCylinder( const Matrix44& matrix )
{
	const RigidTransform pose( GetScaledTransformFromMatrix44( matrix ) );
	return Cylinder( Segment( Vec3( 0.0f, -0.6f, 0.0f ), Vec3( 0.0f, 0.6f, 0.0f ) ), 0.4f ).Transformed( pose );
}

void DrawLabShape( LabShape shape, const Matrix44& matrix, const Color& color, float fillAlpha )
{
	const Color fill = color.WithAlpha( color.a * fillAlpha );
	switch( shape )
	{
	case LabShape::Segment:
	{
		const Segment segment = MakeLabSegment( matrix );
		debugDraw::DrawLine( segment.a, segment.b, color );
		break;
	}
	case LabShape::Ray:
		debugDraw::DrawRay( MakeLabRay( matrix ), 1.5f, color );
		break;
	case LabShape::Plane:
		debugDraw::DrawPlane( MakeLabPlane( matrix ), Vec3( matrix.col[3] ), kPlaneSize, color );
		break;
	case LabShape::Sphere:
	{
		const Sphere sphere   = MakeLabSphere( matrix );
		const Quat   rotation = GetScaledTransformFromMatrix44( matrix ).rotation;
		debugDraw::DrawSphere( sphere, rotation, fill, true, true );
		debugDraw::DrawSphere( sphere, rotation, color );
		break;
	}
	case LabShape::AxisAlignedBox:
		debugDraw::DrawAxisAlignedBox( MakeLabAxisAlignedBox( matrix ), fill, true, true );
		debugDraw::DrawAxisAlignedBox( MakeLabAxisAlignedBox( matrix ), color );
		break;
	case LabShape::OrientedBox:
		debugDraw::DrawOrientedBox( MakeLabOrientedBox( matrix ), fill, true, true );
		debugDraw::DrawOrientedBox( MakeLabOrientedBox( matrix ), color );
		break;
	case LabShape::Capsule:
	{
		const Capsule capsule  = MakeLabCapsule( matrix );
		const Quat    rotation = GetScaledTransformFromMatrix44( matrix ).rotation;
		debugDraw::DrawCapsule( capsule, rotation, fill, true, true );
		debugDraw::DrawCapsule( capsule, rotation, color );
		break;
	}
	case LabShape::Triangle:
	{
		const Triangle triangle = MakeLabTriangle( matrix );
		if( fill.a > 0.0f )
		{
			debugDraw::DrawTriangle( triangle.a, triangle.b, triangle.c, fill );
		}
		debugDraw::DrawLine( triangle.a, triangle.b, color );
		debugDraw::DrawLine( triangle.b, triangle.c, color );
		debugDraw::DrawLine( triangle.c, triangle.a, color );
		break;
	}
	case LabShape::Frustum:
		debugDraw::DrawFrustum( MakeLabFrustum( matrix ), color );
		break;
	case LabShape::Cylinder:
	{
		const Cylinder cylinder = MakeLabCylinder( matrix );
		const Quat     rotation = GetScaledTransformFromMatrix44( matrix ).rotation;
		debugDraw::DrawCylinder( cylinder, rotation, fill, true, true );
		debugDraw::DrawCylinder( cylinder, rotation, color );
		break;
	}
	case LabShape::Hull:
	{
		const ConvexHull hull = MakeLabConvexHull( matrix );
		debugDraw::DrawConvexHull( hull, Matrix44(), fill, true, true );
		debugDraw::DrawConvexHull( hull, Matrix44(), color );
		break;
	}
	case LabShape::Count:
		break;
	}
}

void DrawLitLabShape( LabShape shape, const Matrix44& matrix, const Color& color )
{
	for( const EditorDebugDraw::Triangle& triangle : MakeTriangles( shape, matrix * MakeScale( Vec3::V_One * Scalar( kLitSize ) ) ) )
	{
		debugDraw::DrawTriangle( triangle.a, triangle.b, triangle.c, GetLitColor( triangle.a, triangle.b, triangle.c, color ) );
	}
}

void DrawLabText( const Vec3& position, const char* text, const Color& color )
{
	const RenderCamera* camera = App::GetRenderer().GetCamera();
	if( camera == nullptr )
		return;

	const rect size = App::GetRenderer().GetRenderTarget().GetSize();
	const Vec4 clip = camera->GetProjectionMatrix( size ) * camera->GetViewMatrix() * Vec4( position, 1.0f );
	if( clip.w <= 0.0f )
		return;

	// Note: From -1..1 with y up to pixels from the top left
	const ImVec2 start    = ImGui::GetMainViewport()->Pos;
	const ImVec2 textSize = ImGui::CalcTextSize( text );
	const float  x        = ( clip.x / clip.w + 1.0f ) * 0.5f * static_cast<float>( size.x );
	const float  y        = ( 1.0f - clip.y / clip.w ) * 0.5f * static_cast<float>( size.y );
	const ImU32  packed   = ImGui::GetColorU32( ImVec4( color.r, color.g, color.b, color.a ) );
	ImGui::GetBackgroundDrawList()->AddText( ImVec2( start.x + x - textSize.x * 0.5f, start.y + y - textSize.y * 0.5f ), packed, text );
}

bool RaycastLabShape( LabShape shape, const Matrix44& matrix, const Ray& ray, RayHit& outHit )
{
	switch( shape )
	{
	case LabShape::Plane:
		return Raycast( ray, MakeLabPlane( matrix ), outHit ) && outHit.point.Distance( Vec3( matrix[3] ) ) <= kPlaneSize * 0.5f;
	case LabShape::Sphere:
		return Raycast( ray, MakeLabSphere( matrix ), outHit );
	case LabShape::AxisAlignedBox:
		return Raycast( ray, MakeLabAxisAlignedBox( matrix ), outHit );
	case LabShape::OrientedBox:
		return Raycast( ray, MakeLabOrientedBox( matrix ), outHit );
	case LabShape::Capsule:
		return Raycast( ray, MakeLabCapsule( matrix ), outHit );
	case LabShape::Triangle:
		return Raycast( ray, MakeLabTriangle( matrix ), outHit );
	case LabShape::Cylinder:
		return Raycast( ray, MakeLabCylinder( matrix ), outHit );
	default:
		return false;
	}
}

void DrawLabPoint( const Vec3& point, const Color& color )
{
	debugDraw::DrawSphere( Sphere( point, 0.04f ), color, false );
}
