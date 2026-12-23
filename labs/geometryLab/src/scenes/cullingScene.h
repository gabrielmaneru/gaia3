#pragma once

#include "labScene.h"

#include <core/math/shapes/orientedBox.h>
#include <core/math/spatial/dynamicBvh.h>

#include <vector>

// A field of long, turned boxes culled by a second camera's frustum through a dynamic tree of their world boxes, as
// the renderer culls its renderables, with an exact test of each kept box on top
class CullingScene : public LabScene
{
public:
	CullingScene();

	const char* GetName() const override { return "Frustum culling"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;

private:
	struct Item
	{
		Vec3  center;
		float yaw   = 0.0f;
		float speed = 0.0f;
		u32   leaf  = DynamicBvh::kNoNode;
	};

	// Note: The items on a grid from the seed, and the tree from scratch
	void Build();

	OrientedBox GetItemBox( const Item& item ) const;

	u32  m_Camera    = 0;
	int  m_Side      = 16;
	bool m_bSpinning = true;
	bool m_bExact    = true;

	std::vector<Item> m_Items;
	DynamicBvh        m_Tree = DynamicBvh( 0.2f );

	// Note: The last update's results, for the window
	BvhStats m_Stats;
	u32      m_Kept        = 0;
	u32      m_Culled      = 0;
	u32      m_CulledExact = 0;
	u32      m_Missed      = 0;
};
