#include "closestPointScene.h"

#include "labShapes.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/geometry/closestPoint.h>
#include <core/math/rigidTransform.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <math.h>

ClosestPointScene::ClosestPointScene()
{
	AddSetup( GetName(), "The nearest point of the shape, in yellow, to the one in white." ).view.distance = 6.0f;
	SetHelp( "Solid shapes keep a point that is inside them, so the distance is zero there. The last two tests use a segment instead "
	         "of a point." );

	m_Query = AddHandle( "Query", Vec3( 1.5f, 1.0f, 0.5f ) );
	m_Shape = AddHandle( "Shape", Vec3::V_Zero );

	// Note: Turned, so an oriented box isn't the same as an axis aligned one
	GetHandle( m_Shape ).transform.rotation = GetQuatFromEuler( Vec3( 20.0f, 35.0f, 15.0f ) );

	// Note: Goes around the shape, and through it at times. The rotation is for the tests with a segment
	SetPath( m_Query, []( float time ) {
		const Vec3 place( 1.6f * sinf( time * 0.6f ), 0.8f * sinf( time * 0.9f ), 1.2f * cosf( time * 0.45f ) );
		return ScaledTransform( RigidTransform( place, GetQuatFromEuler( Vec3( 0.0f, time * 40.0f, time * 25.0f ) ) ), Vec3::V_One );
	} );
}

const char* ClosestPointScene::GetTestName( Test test )
{
	switch( test )
	{
	case Test::Segment:
		return "Point and segment";
	case Test::Plane:
		return "Point and plane";
	case Test::Sphere:
		return "Point and sphere";
	case Test::AxisAlignedBox:
		return "Point and axis aligned box";
	case Test::OrientedBox:
		return "Point and oriented box";
	case Test::Capsule:
		return "Point and capsule";
	case Test::Triangle:
		return "Point and triangle";
	case Test::SegmentAndSegment:
		return "Segment and segment";
	case Test::SegmentAndTriangle:
		return "Segment and triangle";
	case Test::Count:
		break;
	}
	return "";
}

LabShape ClosestPointScene::GetTestShape( Test test )
{
	switch( test )
	{
	case Test::Segment:
	case Test::SegmentAndSegment:
		return LabShape::Segment;
	case Test::Plane:
		return LabShape::Plane;
	case Test::Sphere:
		return LabShape::Sphere;
	case Test::AxisAlignedBox:
		return LabShape::AxisAlignedBox;
	case Test::OrientedBox:
		return LabShape::OrientedBox;
	case Test::Capsule:
		return LabShape::Capsule;
	case Test::Triangle:
	case Test::SegmentAndTriangle:
	case Test::Count:
		break;
	}
	return LabShape::Triangle;
}

void ClosestPointScene::Update()
{
	const Matrix44 queryMatrix = GetHandleMatrix( m_Query );
	const Matrix44 shapeMatrix = GetHandleMatrix( m_Shape );
	const Vec3     point       = GetHandlePosition( m_Query );
	const Segment  query       = MakeLabSegment( queryMatrix );

	m_OnQuery = point;
	switch( m_Test )
	{
	case Test::Segment:
		m_OnShape = GetClosestPoint( MakeLabSegment( shapeMatrix ), point );
		DrawLabShape( LabShape::Segment, shapeMatrix, Color::V_LightBlue );
		break;
	case Test::Plane:
		m_OnShape = GetClosestPoint( MakeLabPlane( shapeMatrix ), point );
		DrawLabShape( LabShape::Plane, shapeMatrix, Color::V_LightBlue );
		break;
	case Test::Sphere:
		m_OnShape = GetClosestPoint( MakeLabSphere( shapeMatrix ), point );
		DrawLabShape( LabShape::Sphere, shapeMatrix, Color::V_LightBlue );
		break;
	case Test::AxisAlignedBox:
		m_OnShape = GetClosestPoint( MakeLabAxisAlignedBox( shapeMatrix ), point );
		DrawLabShape( LabShape::AxisAlignedBox, shapeMatrix, Color::V_LightBlue );
		break;
	case Test::OrientedBox:
		m_OnShape = GetClosestPoint( MakeLabOrientedBox( shapeMatrix ), point );
		DrawLabShape( LabShape::OrientedBox, shapeMatrix, Color::V_LightBlue );
		break;
	case Test::Capsule:
		m_OnShape = GetClosestPoint( MakeLabCapsule( shapeMatrix ), point );
		DrawLabShape( LabShape::Capsule, shapeMatrix, Color::V_LightBlue );
		break;
	case Test::Triangle:
		m_OnShape = GetClosestPoint( MakeLabTriangle( shapeMatrix ), point );
		DrawLabShape( LabShape::Triangle, shapeMatrix, Color::V_LightBlue );
		break;
	case Test::SegmentAndSegment:
		GetClosestPoints( query, MakeLabSegment( shapeMatrix ), m_OnQuery, m_OnShape );
		DrawLabShape( LabShape::Segment, shapeMatrix, Color::V_LightBlue );
		break;
	case Test::SegmentAndTriangle:
		GetClosestPoints( query, MakeLabTriangle( shapeMatrix ), m_OnQuery, m_OnShape );
		DrawLabShape( LabShape::Triangle, shapeMatrix, Color::V_LightBlue );
		break;
	case Test::Count:
		break;
	}

	if( IsSegmentQuery() )
	{
		DrawLabShape( LabShape::Segment, queryMatrix, Color::V_White );
	}
	DrawLabPoint( m_OnQuery, Color::V_White );
	DrawLabPoint( m_OnShape, Color::V_Yellow );
	debugDraw::DrawLine( m_OnQuery, m_OnShape, Color::V_Yellow, false );
}

bool ClosestPointScene::GetHandleShape( u32 handle, LabShape& outShape ) const
{
	if( handle != m_Shape )
		return false;

	outShape = GetTestShape( m_Test );
	return true;
}

void ClosestPointScene::DrawWindow()
{
	if( ImGui::BeginCombo( "Test", GetTestName( m_Test ) ) )
	{
		for( u32 i = 0; i < static_cast<u32>( Test::Count ); ++i )
		{
			const Test test = static_cast<Test>( i );
			if( ImGui::Selectable( GetTestName( test ), test == m_Test ) )
			{
				m_Test = test;
			}
		}
		ImGui::EndCombo();
	}
}

void ClosestPointScene::DrawDetails()
{
	ImGui::Text( "Distance %.4f", m_OnQuery.Distance( m_OnShape ) );
	ImGui::Text( "On the shape %.3f %.3f %.3f", m_OnShape.x, m_OnShape.y, m_OnShape.z );
	if( IsSegmentQuery() )
	{
		ImGui::Text( "On the query %.3f %.3f %.3f", m_OnQuery.x, m_OnQuery.y, m_OnQuery.z );
	}
}
