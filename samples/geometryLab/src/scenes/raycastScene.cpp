#include "raycastScene.h"

#include <editor/debugDraw.h>
#include <gfx/color.h>
#include <gfx/model/polygonPrimitives.h>
#include <math/matrixTransforms.h>

#include <imgui.h>

RaycastScene::RaycastScene()
{
	m_Ray    = AddHandle( "Ray", Vec3( -2.5f, 0.2f, 0.1f ) );
	m_Target = AddHandle( "Target", Vec3::V_Zero );
	PolygonPrimitives::MakeCylinder( 0.5f, 1.2f, 12 ).BuildModelData( m_Mesh );
}

const char* RaycastScene::GetDescription() const
{
	return "The ray goes from its handle along the handle's X. Turn it with the gizmo to sweep it over the target. "
	       "The hit is in yellow, with its normal, facing back toward the ray. Starting inside a solid shape hits "
	       "at the start, and a plane or a triangle is hit from either side.";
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
		return "Mesh, a cylinder";
	case Target::Count:
		break;
	}
	return "";
}

bool RaycastScene::GetHandleShape( u32 handle, LabShape& outShape ) const
{
	if( handle != m_Target || m_Kind == Target::Mesh )
		return false;

	// Note: The targets before the mesh are in LabShape's order, from its plane
	outShape = static_cast<LabShape>( static_cast<u32>( LabShape::Plane ) + static_cast<u32>( m_Kind ) );
	return true;
}

void RaycastScene::Update()
{
	const Matrix44 targetMatrix = GetHandleMatrix( m_Target );
	const Ray      ray          = MakeLabRay( GetHandleMatrix( m_Ray ) );

	LabShape shape;
	if( GetHandleShape( m_Target, shape ) )
	{
		m_bHit = RaycastLabShape( shape, targetMatrix, ray, m_Hit );
		DrawLabShape( shape, targetMatrix, Color::V_LightBlue );
	}
	else
	{
		std::vector<Vec3> positions;
		positions.reserve( m_Mesh.positions.size() );
		for( const Vec3& position : m_Mesh.positions )
		{
			positions.push_back( TransformPoint( targetMatrix, position ) );
		}
		m_bHit = Raycast( ray, positions, m_Mesh.indices, m_Hit, m_Triangle );

		for( u64 i = 0; i + 2 < m_Mesh.indices.size(); i += 3 )
		{
			const Color& color = m_bHit && i / 3 == m_Triangle ? Color::V_Yellow : Color::V_LightBlue;
			const Vec3&  a     = positions[m_Mesh.indices[i]];
			const Vec3&  b     = positions[m_Mesh.indices[i + 1]];
			const Vec3&  c     = positions[m_Mesh.indices[i + 2]];
			debugDraw::DrawLine( a, b, color );
			debugDraw::DrawLine( b, c, color );
			debugDraw::DrawLine( c, a, color );
		}
	}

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
				m_Kind = target;
			}
		}
		ImGui::EndCombo();
	}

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
		ImGui::Text( "Triangle %u of %llu", m_Triangle, static_cast<unsigned long long>( m_Mesh.GetTriangleCount() ) );
	}
}
