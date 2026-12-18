#include "meshContactScene.h"

#include "labColliders.h"
#include "labModels.h"

#include <editor/debugDraw.h>
#include <math/conversions.h>
#include <physics/collider/triangleCollider.h>
#include <physics/contacts/contacts.h>
#include <physics/shapes/collisionMesh.h>

#include <imgui.h>

namespace
{
// Note: Squares of one unit around the origin, along and up from it when standing
void AddSquares( ModelData& model, const Vec3& corner, const Vec3& along, const Vec3& across, u32 count )
{
	for( u32 i = 0; i < count * count; ++i )
	{
		const Vec3 start = corner + along * Scalar( static_cast<float>( i % count ) ) + across * Scalar( static_cast<float>( i / count ) );
		const u32  first = static_cast<u32>( model.positions.size() );
		model.positions.insert( model.positions.end(), { start, start + along, start + along + across, start + across } );
		model.indices.insert( model.indices.end(), { first, first + 1, first + 2, first, first + 2, first + 3 } );
	}
}
} // namespace

MeshContactScene::MeshContactScene()
{
	m_Shape                                 = AddHandle( "Shape", Vec3( 0.2f, 0.4f, 0.3f ) );
	GetHandle( m_Shape ).transform.rotation = GetQuatFromEuler( Vec3( 0.0f, 25.0f, 0.0f ) );
	Build();
}

const char* MeshContactScene::GetDescription() const
{
	return "A shape against a static mesh, which only its front stops. The triangles it touches are in orange, and the "
	       "ones that push the same way share their points. The edges inside a flat floor give no contacts of their "
	       "own, so nothing sliding over it would catch on them.";
}

const char* MeshContactScene::GetMeshName( Mesh mesh )
{
	switch( mesh )
	{
	case Mesh::Floor:
		return "Floor";
	case Mesh::Corner:
		return "Floor and wall";
	case Mesh::Cylinder:
		return GetLabModelName( LabModel::Cylinder );
	case Mesh::Suzanne:
		return GetLabModelName( LabModel::Suzanne );
	case Mesh::Bunny:
		return GetLabModelName( LabModel::Bunny );
	case Mesh::Count:
		break;
	}
	return "";
}

void MeshContactScene::Build()
{
	m_Model = ModelData();
	switch( m_Mesh )
	{
	case Mesh::Corner:
		AddSquares( m_Model, Vec3( 2.0f, 0.0f, 2.0f ), Vec3::V_Up, -Vec3::V_Back, 4 );
		[[fallthrough]];
	case Mesh::Floor:
		AddSquares( m_Model, Vec3( -2.0f, 0.0f, 2.0f ), Vec3::V_Right, -Vec3::V_Back, 4 );
		break;
	case Mesh::Cylinder:
		m_Model = GetLabModel( LabModel::Cylinder );
		break;
	case Mesh::Suzanne:
		m_Model = GetLabModel( LabModel::Suzanne );
		break;
	case Mesh::Bunny:
		m_Model = GetLabModel( LabModel::Bunny );
		break;
	case Mesh::Count:
		break;
	}

	m_MeshCollider.SetMesh( new_shared<CollisionMesh>( m_Model.positions, m_Model.indices ) );
}

unique<Collider> MeshContactScene::MakeCollider() const
{
	const ScaledTransform& transform = GetHandles()[m_Shape].transform;
	unique<Collider>       collider  = MakeLabCollider( m_Type, transform.scale );
	collider->SetPose( RigidTransform( transform ) );
	return collider;
}

void MeshContactScene::Update()
{
	const unique<Collider> collider = MakeCollider();

	m_Manifolds.clear();
	AddContacts( *collider, m_MeshCollider, m_Manifolds );

	DrawLabModel( m_Model, m_Model.positions, Color::V_Gray );
	DrawLabCollider( *collider, Color::V_White );
	for( const ContactManifold& manifold : m_Manifolds )
	{
		DrawLabContacts( manifold );
		for( u32 i = 0; i < manifold.pointCount; ++i )
		{
			const Triangle triangle = m_MeshCollider.GetMesh()->GetTriangle( TriangleCollider::GetSurfaceTriangle( manifold.points[i].feature.second ) );
			debugDraw::DrawLine( triangle.a, triangle.b, Color::V_Orange, false );
			debugDraw::DrawLine( triangle.b, triangle.c, Color::V_Orange, false );
			debugDraw::DrawLine( triangle.c, triangle.a, Color::V_Orange, false );
		}
	}
}

bool MeshContactScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	return RaycastLabCollider( *MakeCollider(), ray, outHit );
}

void MeshContactScene::DrawWindow()
{
	EditLabColliderType( "Shape", m_Type );
	if( ImGui::BeginCombo( "Mesh", GetMeshName( m_Mesh ) ) )
	{
		for( u32 i = 0; i < static_cast<u32>( Mesh::Count ); ++i )
		{
			const Mesh mesh = static_cast<Mesh>( i );
			if( ImGui::Selectable( GetMeshName( mesh ), mesh == m_Mesh ) )
			{
				m_Mesh = mesh;
				Build();
			}
		}
		ImGui::EndCombo();
	}

	ImGui::Text( "%u triangles", m_MeshCollider.GetMesh()->GetTriangleCount() );
	DrawLabContactsText( m_Manifolds );
}
