#include "shapesScene.h"

#include "labShapes.h"

#include <core/math/conversions.h>
#include <core/math/rigidTransform.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <math.h>

namespace
{
struct ShapePlace
{
	LabShape shape;

	// Note: From the middle of the scene
	float x;
	float y;

	// Note: How much its path stretches it along each axis
	Vec3 stretch;
};

// Note: The solid shapes go first, and then the ones that have little to show
const ShapePlace kPlaces[] = {

    // Note: Both boxes hold the same lit one, to compare them
    { LabShape::AxisAlignedBox, -3.6f, 1.9f, Vec3( 0.5f, -0.3f, 0.4f ) },
    { LabShape::OrientedBox, -1.2f, 1.9f, Vec3( 0.5f, -0.3f, 0.4f ) },
    { LabShape::Sphere, 1.2f, 1.9f, Vec3( 0.5f, -0.4f, -0.4f ) },
    { LabShape::Capsule, 3.6f, 1.9f, Vec3( 0.7f, -0.2f, -0.4f ) },
    { LabShape::Hull, -3.6f, -0.4f, Vec3( 0.5f, -0.3f, 0.2f ) },
    { LabShape::Triangle, -1.2f, -0.4f, Vec3( 0.4f, -0.3f, 0.0f ) },
    { LabShape::Cylinder, 1.2f, -0.4f, Vec3::V_Zero },
    { LabShape::Frustum, 3.6f, -0.4f, Vec3::V_Zero },
    { LabShape::Segment, -2.4f, -2.3f, Vec3( 0.4f, 0.0f, 0.0f ) },
    { LabShape::Ray, 0.0f, -2.3f, Vec3::V_Zero },
    { LabShape::Plane, 2.4f, -2.3f, Vec3::V_Zero },
};
} // namespace

ShapesScene::ShapesScene()
{
	LabSetup& setup     = AddSetup( GetName(), "What a shape becomes when it is turned and stretched." );
	setup.view.distance = 9.0f;
	setup.view.yaw      = 12.0f;
	setup.view.pitch    = -10.0f;
	SetHelp( "Both boxes hold the same lit one: the axis aligned grows as it turns, and the oriented always fits. A sphere and a "
	         "capsule stay round, so their radius takes the largest stretch. A cylinder can only be moved and turned." );

	for( const ShapePlace& place : kPlaces )
	{
		const Vec3 position( place.x, place.y, 0.0f );
		const u32  handle = AddHandle( GetLabShapeName( place.shape ), position );
		SetPath( handle, [position, stretch = place.stretch]( float time ) {
			const Quat  rotation = GetQuatFromEuler( Vec3( 30.0f * sinf( time * 0.7f ), 25.0f * time, 25.0f * sinf( time * 0.5f ) ) );
			const float amount   = 0.5f - 0.5f * cosf( time * 1.1f );
			return ScaledTransform( RigidTransform( position, rotation ), Vec3::V_One + stretch * Scalar( amount ) );
		} );
	}
}

void ShapesScene::Update()
{
	for( u32 i = 0; i < GetHandles().size(); ++i )
	{
		constexpr float kNameHeight = 1.05f;

		const LabShape shape = kPlaces[i].shape;
		DrawLitLabShape( shape, GetHandleMatrix( i ), Color::V_LightBlue );

		// Note: Only the axis aligned box is larger than the lit one, so the others don't need a fill
		DrawLabShape( shape, GetHandleMatrix( i ), Color::V_White, shape == LabShape::AxisAlignedBox ? kLabFillAlpha : 0.0f );
		DrawLabText( GetHandlePosition( i ) - Vec3::V_Up * Scalar( kNameHeight ), GetLabShapeName( shape ), Color::V_LightGray );
	}
}

bool ShapesScene::GetHandleShape( u32 handle, LabShape& outShape ) const
{
	outShape = kPlaces[handle].shape;
	return true;
}

void ShapesScene::DrawDetails()
{
	const u32 selected = GetSelected();
	if( selected == kNoHandle )
	{
		ImGui::TextUnformatted( "Select a shape to see its values" );
		return;
	}

	const Matrix44 matrix = GetHandleMatrix( selected );
	switch( kPlaces[selected].shape )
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
	case LabShape::Cylinder:
	{
		const Cylinder cylinder = MakeLabCylinder( matrix );
		ImGui::Text( "Length %.3f", cylinder.segment.GetLength() );
		ImGui::Text( "Radius %.3f", cylinder.radius );
		break;
	}
	case LabShape::Hull:
		ImGui::Text( "Volume %.3f", MakeLabConvexHull( matrix ).GetVolume() );
		break;
	case LabShape::Count:
		break;
	}
}
