#include "raycastScene.h"

#include <core/editor/debugDraw.h>
#include <core/utils/color.h>

#include <imgui.h>

RaycastScene::RaycastScene()
{
	m_Ray    = AddHandle( "Ray", Vec3( -2.5f, 0.2f, 0.1f ) );
	m_Target = AddHandle( "Target", Vec3::V_Zero );
}

const char* RaycastScene::GetDescription() const
{
	return "The ray goes from its handle along the handle's X. Turn it with the gizmo to sweep it over the target. "
	       "The hit is in yellow, with its normal, facing back toward the ray. Starting inside a solid shape hits "
	       "at the start, and a plane or a triangle is hit from either side. A mesh tests every triangle, so the dragon's "
	       "200 thousand are slow until the bounding volume hierarchy.";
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
		const ModelDrawData&    model  = GetLabModel( m_Model );
		const std::vector<Vec3> points = GetLabModelPoints( model, targetMatrix );
		m_bHit                         = Raycast( ray, points, model.indices, m_Hit, m_Triangle );
		DrawLabModel( model, points, Color::V_LightBlue, m_bHit ? m_Triangle : kNoTriangle );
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
	if( m_Kind == Target::Mesh && ImGui::BeginCombo( "Model", GetLabModelName( m_Model ) ) )
	{
		for( u32 i = 0; i < static_cast<u32>( LabModel::Count ); ++i )
		{
			const LabModel model = static_cast<LabModel>( i );
			if( ImGui::Selectable( GetLabModelName( model ), model == m_Model ) )
			{
				m_Model = model;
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
		ImGui::Text( "Triangle %u of %llu", m_Triangle, static_cast<unsigned long long>( GetLabModel( m_Model ).GetTriangleCount() ) );
	}
}
