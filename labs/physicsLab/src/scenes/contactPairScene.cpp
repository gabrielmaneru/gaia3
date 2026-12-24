#include "contactPairScene.h"

#include "labColliders.h"

#include <core/math/conversions.h>
#include <core/math/rigidTransform.h>
#include <core/physics/contacts/contacts.h>

#include <imgui.h>

#include <math.h>

ContactPairScene::ContactPairScene()
{
	AddSetup( GetName(), "Where two shapes touch, and how deep." ).view.distance = 6.0f;
	SetHelp( "Up to four points, each with how deep the shapes overlap there in red, and the normal in yellow, from the first shape "
	         "to the second. A box flat on another keeps four points, and crossed edges only one." );

	m_First  = AddHandle( "First", Vec3::V_Zero );
	m_Second = AddHandle( "Second", Vec3( 0.3f, 0.9f, 0.2f ) );

	GetHandle( m_First ).transform.scale     = Vec3( 2.0f, 1.0f, 2.0f );
	GetHandle( m_Second ).transform.rotation = GetQuatFromEuler( Vec3( 0.0f, 30.0f, 0.0f ) );

	// Note: The second one lands on the first, slides to its edges while it turns, and goes up again
	SetPath( m_Second, []( float time ) {
		const Vec3 place( 0.9f * sinf( time * 0.7f ), 1.1f + 0.25f * cosf( time * 0.9f ), 0.5f * sinf( time * 0.5f ) );
		const Vec3 euler( 0.0f, time * 25.0f, 12.0f * sinf( time * 0.35f ) );
		return ScaledTransform( RigidTransform( place, GetQuatFromEuler( euler ) ), Vec3::V_One );
	} );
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
}

void ContactPairScene::DrawDetails()
{
	ImGui::Checkbox( "Second moved out by the depth", &m_bShowApart );
	DrawLabContactsText( m_Manifolds );
}
