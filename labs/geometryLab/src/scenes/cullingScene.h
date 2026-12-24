#pragma once

#include "labScene.h"

#include <core/math/shapes/orientedBox.h>
#include <core/math/spatial/dynamicBvh.h>

#include <vector>

// Many long, turned boxes, culled with the frustum of a second camera. It uses a dynamic tree of their world boxes, like the renderer, and
// then an exact test of each box that the tree finds
class CullingScene : public LabScene
{
public:
	CullingScene();

	const char* GetName() const override { return "Frustum culling"; }

	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;

private:
	struct Item
	{
		Vec3  center;
		float yaw   = 0.0f;
		float speed = 0.0f;
		u32   leaf  = DynamicBvh::kNoNode;
	};

	// Note: Makes the boxes again on a grid, with their sizes and turns from the seed, and the tree
	void Build();

	OrientedBox GetItemBox( const Item& item ) const;

	u32  m_Camera = 0;
	int  m_Side   = 16;
	bool m_bExact = true;

	std::vector<Item> m_Items;
	DynamicBvh        m_Tree = DynamicBvh( 0.2f );

	// Note: The results of the last update, for the window
	BvhStats m_Stats;
	u32      m_Kept        = 0;
	u32      m_Culled      = 0;
	u32      m_CulledExact = 0;
	u32      m_Missed      = 0;
};
