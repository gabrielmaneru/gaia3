#pragma once

#include "labColliders.h"
#include "labScene.h"

#include <core/model/modelDrawData.h>
#include <core/physics/collider/meshCollider.h>
#include <core/physics/contacts/contactManifold.h>
#include <core/system/types.h>

#include <vector>

// A shape against a mesh, with the triangles it touches
class MeshContactScene : public LabScene
{
public:
	MeshContactScene();

	const char* GetName() const override { return "Contacts with a mesh"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;

private:
	enum class Mesh : u8
	{
		Floor,
		Corner,
		Cylinder,
		Suzanne,
		Bunny,
		Count
	};

	static const char* GetMeshName( Mesh mesh );

	void Build();

	unique<Collider> MakeCollider() const { return MakeLabCollider( m_Type, GetHandles()[m_Shape].transform.scale ); }

	// Note: Where its handle is
	RigidTransform GetPose() const { return RigidTransform( GetHandles()[m_Shape].transform ); }

	u32          m_Shape = 0;
	ColliderType m_Type  = ColliderType::Box;
	Mesh         m_Mesh  = Mesh::Floor;

	ModelDrawData m_Model;
	MeshCollider  m_MeshCollider;

	// Note: The last update's results, for the window
	std::vector<ContactManifold> m_Manifolds;
};
