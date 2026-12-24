#pragma once

#include "labScene.h"

#include <core/physics/collider/collider.h>
#include <core/physics/contacts/contactManifold.h>

#include <vector>

// Two shapes and the points where they touch
class ContactPairScene : public LabScene
{
public:
	ContactPairScene();

	const char* GetName() const override { return "Contacts"; }

	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;

private:
	unique<Collider> MakeCollider( u32 handle ) const;

	u32          m_First      = 0;
	u32          m_Second     = 0;
	ColliderType m_FirstType  = ColliderType::Box;
	ColliderType m_SecondType = ColliderType::Box;
	bool         m_bShowApart = false;

	// Note: The results of the last update, for the window
	std::vector<ContactManifold> m_Manifolds;
};
