#include "raycastScene.h"

#include <core/editor/debugDraw.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/rigidTransform.h>
#include <core/utils/color.h>

#include <imgui.h>

#include <math.h>

RaycastScene::RaycastScene()
{
	AddSetup( GetName(), "Where the ray hits the shape, in yellow, and the normals along its way." ).view.distance = 7.0f;
	SetHelp( "The ray goes along the X of its handle, so rotate it to sweep it over the target. Starting inside a solid shape hits "
	         "at the start, and a plane or a triangle is hit from either side. A mesh here "
	         "tests every triangle, and the Bounding volume hierarchy scene shows how to skip most of them." );

	m_Ray    = AddHandle( "Ray", Vec3( -2.5f, 0.2f, 0.1f ) );
	m_Target = AddHandle( "Target", Vec3::V_Zero );

	SetTarget( m_Kind );

	// Note: Sweeps over the target from one side to the other, a bit lower or higher each time
	SetPath( m_Ray, [start = GetHandlePosition( m_Ray )]( float time ) {
		const Vec3 euler( 0.0f, 11.0f * sinf( time * 2.3f ), 8.0f * sinf( time * 0.37f ) - 5.0f );
		return ScaledTransform( RigidTransform( start, GetQuatFromEuler( euler ) ), Vec3::V_One );
	} );
}

void RaycastScene::SetTarget( Target target )
{
	m_Kind = target;
	m_Trail.clear();
	GetHandle( m_Target ).transform.rotation = GetQuatFromEuler( target == Target::Plane ? Vec3( 0.0f, 20.0f, 55.0f ) : Vec3( 20.0f, 40.0f, 0.0f ) );
}

const char* RaycastScene::GetTargetName( Target target )
{
	switch( target )
	{
	case Target::Plane:
		return "Plane";
	case Target::Sphere:
		return "Sphere";
	case Target::AxisAlignedBox:
		return "Axis aligned box";
	case Target::OrientedBox:
		return "Oriented box";
	case Target::Capsule:
		return "Capsule";
	case Target::Triangle:
		return "Triangle";
	case Target::Mesh:
		return "Mesh";
	case Target::Count:
		break;
	}
	return "";
}

bool RaycastScene::GetHandleShape( u32 handle, LabShape& outShape ) const
{
	if( handle != m_Target || m_Kind == Target::Mesh )
		return false;

	// Note: The targets that aren't the mesh have the order of LabShape, starting at its plane
	outShape = static_cast<LabShape>( static_cast<u32>( LabShape::Plane ) + static_cast<u32>( m_Kind ) );
	return true;
}

void RaycastScene::UpdateTrail( const Matrix44& targetMatrix )
{
	constexpr u64   kLongest = 300;
	constexpr float kLength  = 0.15f;

	if( !IsClose( targetMatrix, m_TrailTarget, 0.0f ) )
	{
		m_Trail.clear();
		m_TrailTarget = targetMatrix;
	}
	if( m_bHit && ( m_Trail.empty() || m_Trail.back().point != m_Hit.point ) )
	{
		m_Trail.push_back( m_Hit );
	}
	if( m_Trail.size() > kLongest )
	{
		m_Trail.pop_front();
	}
	for( u64 i = 0; i < m_Trail.size(); ++i )
	{
		// Note: The oldest are the faintest
		const float alpha = static_cast<float>( i + 1 ) / static_cast<float>( m_Trail.size() );
		debugDraw::DrawLine( m_Trail[i].point, m_Trail[i].point + m_Trail[i].normal * Scalar( kLength ), Color::V_Orange.WithAlpha( alpha ) );
	}
}

void RaycastScene::RaycastModel( const Ray& ray, const Matrix44& matrix )
{
	const LabMesh& model = GetLabModel( m_Model );
	if( m_PointsModel != m_Model || !IsClose( matrix, m_PointsMatrix, 0.0f ) )
	{
		m_Points       = GetLabModelPoints( model, matrix );
		m_PointsModel  = m_Model;
		m_PointsMatrix = matrix;
	}

	m_ModelView.Show( m_Model, matrix );
	m_bHit = Raycast( ray, m_Points, model.indices, m_Hit, m_Triangle );
	if( m_bHit )
	{
		const u32* corners = &model.indices[m_Triangle * 3];
		debugDraw::DrawTriangle( m_Points[corners[0]], m_Points[corners[1]], m_Points[corners[2]], Color::V_Yellow, false );
	}
}

void RaycastScene::Update()
{
	const Matrix44 targetMatrix = GetHandleMatrix( m_Target );
	const Ray      ray          = MakeLabRay( GetHandleMatrix( m_Ray ) );

	LabShape shape;
	if( GetHandleShape( m_Target, shape ) )
	{
		// Note: A plane has no end, but only its square can be clicked
		m_bHit = shape == LabShape::Plane ? Raycast( ray, MakeLabPlane( targetMatrix ), m_Hit ) : RaycastLabShape( shape, targetMatrix, ray, m_Hit );
		m_ModelView.Hide();
		DrawLabShape( shape, targetMatrix, Color::V_LightBlue );
	}
	else
	{
		RaycastModel( ray, targetMatrix );
	}

	UpdateTrail( targetMatrix );
	if( m_bHit )
	{
		debugDraw::DrawLine( ray.origin, m_Hit.point, Color::V_White, false );
		debugDraw::DrawRay( Ray( m_Hit.point, ray.direction ), 3.0f, Color::V_Gray );
		debugDraw::DrawRay( Ray( m_Hit.point, m_Hit.normal ), 0.5f, Color::V_Yellow, false );
		DrawLabPoint( m_Hit.point, Color::V_Yellow );
	}
	else
	{
		debugDraw::DrawRay( ray, 6.0f, Color::V_White );
	}
	DrawLabPoint( ray.origin, Color::V_White );
}

void RaycastScene::DrawWindow()
{
	if( ImGui::BeginCombo( "Target", GetTargetName( m_Kind ) ) )
	{
		for( u32 i = 0; i < static_cast<u32>( Target::Count ); ++i )
		{
			const Target target = static_cast<Target>( i );
			if( ImGui::Selectable( GetTargetName( target ), target == m_Kind ) )
			{
				SetTarget( target );
			}
		}
		ImGui::EndCombo();
	}
	if( m_Kind == Target::Mesh && ImGui::BeginCombo( "Model", GetLabModelName( m_Model ) ) )
	{
		for( u32 i = 0; i < static_cast<u32>( LabModel::Count ); ++i )
		{
			const LabModel model = static_cast<LabModel>( i );
			if( ImGui::Selectable( GetLabModelName( model ), model == m_Model ) )
			{
				m_Model = model;
				m_Trail.clear();
			}
		}
		ImGui::EndCombo();
	}
}

void RaycastScene::DrawDetails()
{
	if( !m_bHit )
	{
		ImGui::TextUnformatted( "Missed" );
		return;
	}

	ImGui::Text( "Distance %.4f", m_Hit.distance );
	ImGui::Text( "Point %.3f %.3f %.3f", m_Hit.point.x, m_Hit.point.y, m_Hit.point.z );
	ImGui::Text( "Normal %.3f %.3f %.3f", m_Hit.normal.x, m_Hit.normal.y, m_Hit.normal.z );
	if( m_Kind == Target::Mesh )
	{
		ImGui::Text( "Triangle %u of %u", m_Triangle, GetLabModel( m_Model ).GetTriangleCount() );
	}
}
