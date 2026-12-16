#pragma once

#include "labScene.h"

#include <physics/collider/collider.h>
#include <physics/contacts/contactManifold.h>

#include <vector>

// Two shapes and where they touch
class ContactPairScene : public LabScene
{
public:
	ContactPairScene();

	const char* GetName() const override { return "Contacts of two shapes"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;
	bool RaycastHandle( u32 handle, const Ray& ray, RayHit& outHit ) const override;

private:
	// Note: Where its handle is
	unique<Collider> MakeCollider( u32 handle ) const;

	u32          m_First      = 0;
	u32          m_Second     = 0;
	ColliderType m_FirstType  = ColliderType::Box;
	ColliderType m_SecondType = ColliderType::Box;
	bool         m_bShowApart = false;

	// Note: The last update's results, for the window
	std::vector<ContactManifold> m_Manifolds;
};
