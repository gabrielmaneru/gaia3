#include "contactPairScene.h"

#include "labColliders.h"

#include <core/math/conversions.h>
#include <core/physics/contacts/contacts.h>

#include <imgui.h>

ContactPairScene::ContactPairScene()
{
	m_First  = AddHandle( "First", Vec3::V_Zero );
	m_Second = AddHandle( "Second", Vec3( 0.3f, 0.9f, 0.2f ) );

	GetHandle( m_First ).transform.scale     = Vec3( 2.0f, 1.0f, 2.0f );
	GetHandle( m_Second ).transform.rotation = GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) );
}

const char* ContactPairScene::GetDescription() const
{
	return "Where two shapes touch: up to four points, each with how deep the shapes overlap there in red, and the "
	       "normal in yellow, from the first shape to the second. Move, turn and scale either with the gizmo. A box "
	       "flat on another keeps four points, crossed edges only one.";
}

unique<Collider> ContactPairScene::MakeCollider( u32 handle ) const
{
	return MakeLabCollider( handle == m_First ? m_FirstType : m_SecondType, GetHandles()[handle].transform.scale );
}

void ContactPairScene::Update()
{
	const unique<Collider> firstCollider  = MakeCollider( m_First );
	const unique<Collider> secondCollider = MakeCollider( m_Second );
	const RigidTransform   firstPose( GetHandles()[m_First].transform );
	const RigidTransform   secondPose( GetHandles()[m_Second].transform );
	m_Manifolds.clear();
	AddContacts( *firstCollider, firstPose, *secondCollider, secondPose, m_Manifolds );

	DrawLabCollider( *firstCollider, firstPose, Color::V_LightBlue );
	DrawLabCollider( *secondCollider, secondPose, Color::V_White );
	for( ContactManifold& manifold : m_Manifolds )
	{
		manifold = manifold.Transformed( firstPose );
		manifold.Editor_DebugDraw();
		if( m_bShowApart )
		{
			RigidTransform apart = secondPose;
			apart.position += manifold.normal * Scalar( manifold.GetDepth() );
			DrawLabCollider( *secondCollider, apart, Color::V_Green );
		}
	}
}

bool ContactPairScene::RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const
{
	return RaycastLabCollider( *MakeCollider( handle ), RigidTransform( GetHandles()[handle].transform ), ray, outHit );
}

void ContactPairScene::DrawWindow()
{
	EditLabColliderType( "First", m_FirstType );
	EditLabColliderType( "Second", m_SecondType );
	ImGui::Checkbox( "Second moved out by the depth", &m_bShowApart );
	DrawLabContactsText( m_Manifolds );
}
