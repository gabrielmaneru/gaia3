#pragma once

#include "entityScene.h"

#include <core/physics/collider/collider.h>
#include <core/physics/contacts/contactManifold.h>

#include <vector>

// Bodies that roll down the hills of a mesh, and light up the triangles they touch. The details have a shape to move by hand over it
class TerrainScene : public EntityScene
{
public:
	TerrainScene();

	const char* GetName() const override { return "Terrain"; }

	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;
	void OnClicked( const Ray& ray ) override { PushAt( ray, 5.0f ); }

private:
	void Build() override;

	// Note: Over one of the hills, a different one each time
	RigidTransform MakeStart();

	unique<Collider> MakeCollider() const;
	RigidTransform   GetShapePose() const { return RigidTransform( GetHandles()[m_Shape].transform ); }

	// Note: Finds where the shape of the details touches the terrain
	void UpdateShape();

	// Note: The triangle of the terrain that made the point, from the point's feature
	void DrawTouched( u32 feature ) const;

	int m_Count = 25;

	// Note: The next body that goes back up, counting from 0, and how many places were given
	int m_Next       = 0;
	int m_StartCount = 0;

	u32          m_Shape = 0;
	ColliderType m_Type  = ColliderType::Box;

	// Note: The contacts of the shape in the last update
	std::vector<ContactManifold> m_Manifolds;
};
