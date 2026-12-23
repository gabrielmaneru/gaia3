#include "shapesScene.h"

#include "labShapes.h"

#include <core/utils/color.h>

#include <imgui.h>

ShapesScene::ShapesScene()
{
	constexpr float kSpacing = 2.0f;
	const u32       count    = static_cast<u32>( LabShape::Count );
	for( u32 i = 0; i < count; ++i )
	{
		const float x = ( static_cast<float>( i ) - static_cast<float>( count - 1 ) * 0.5f ) * kSpacing;
		AddHandle( GetLabShapeName( static_cast<LabShape>( i ) ), Vec3( x, 0.0f, 0.0f ) );
	}
}

const char* ShapesScene::GetDescription() const
{
	return "Each shape moved by its handle with Transformed. Turn the axis aligned box to see it grow around the "
	       "turned box, and scale the sphere or capsule unevenly to see them grow to the largest axis.";
}

void ShapesScene::Update()
{
	for( u32 i = 0; i < GetHandles().size(); ++i )
	{
		DrawLabShape( static_cast<LabShape>( i ), GetHandleMatrix( i ), Color::V_LightBlue );
	}
}

bool ShapesScene::GetHandleShape( u32 handle, LabShape& outShape ) const
{
	outShape = static_cast<LabShape>( handle );
	return true;
}

void ShapesScene::DrawWindow()
{
	const u32 selected = GetSelected();
	if( selected == kNoHandle )
	{
		ImGui::TextUnformatted( "Select a shape to see its values" );
		return;
	}

	const Matrix44 matrix = GetHandleMatrix( selected );
	switch( static_cast<LabShape>( selected ) )
	{
	case LabShape::Segment:
	{
		const Segment segment = MakeLabSegment( matrix );
		ImGui::Text( "Length %.3f", segment.GetLength() );
		break;
	}
	case LabShape::Ray:
	{
		const Ray ray = MakeLabRay( matrix );
		ImGui::Text( "Direction %.3f %.3f %.3f", ray.direction.x, ray.direction.y, ray.direction.z );
		break;
	}
	case LabShape::Plane:
	{
		const Plane plane = MakeLabPlane( matrix );
		ImGui::Text( "Normal %.3f %.3f %.3f", plane.normal.x, plane.normal.y, plane.normal.z );
		ImGui::Text( "Distance %.3f", plane.distance );
		break;
	}
	case LabShape::Sphere:
		ImGui::Text( "Radius %.3f", MakeLabSphere( matrix ).radius );
		break;
	case LabShape::AxisAlignedBox:
	{
		const Vec3 halfSize = MakeLabAxisAlignedBox( matrix ).halfSize;
		ImGui::Text( "Half size %.3f %.3f %.3f", halfSize.x, halfSize.y, halfSize.z );
		break;
	}
	case LabShape::OrientedBox:
	{
		const Vec3 halfSize = MakeLabOrientedBox( matrix ).halfSize;
		ImGui::Text( "Half size %.3f %.3f %.3f", halfSize.x, halfSize.y, halfSize.z );
		break;
	}
	case LabShape::Capsule:
	{
		const Capsule capsule = MakeLabCapsule( matrix );
		ImGui::Text( "Length %.3f", capsule.segment.GetLength() );
		ImGui::Text( "Radius %.3f", capsule.radius );
		break;
	}
	case LabShape::Triangle:
	{
		const Triangle triangle = MakeLabTriangle( matrix );
		ImGui::Text( "Area %.3f", triangle.GetArea() );
		break;
	}
	case LabShape::Frustum:
	{
		const Plane& nearPlane = MakeLabFrustum( matrix ).GetNear();
		ImGui::Text( "Near normal %.3f %.3f %.3f", nearPlane.normal.x, nearPlane.normal.y, nearPlane.normal.z );
		break;
	}
	case LabShape::Count:
		break;
	}
}
