#pragma once

#include "labModels.h"
#include "labScene.h"

#include <core/math/spatial/dynamicBvh.h>
#include <core/math/geometry/raycast.h>
#include <core/math/spatial/staticBvh.h>
#include <core/math/shapes/sphere.h>

#include <vector>

// Spheres or a model's triangles in a bounding volume hierarchy, its boxes one depth at a time, and a ray or a frustum
// querying it with how much of the tree they visit
class BvhScene : public LabScene
{
public:
	BvhScene();

	const char* GetName() const override { return "Bounding volume hierarchy"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;

private:
	enum class Items : u8
	{
		Spheres,
		Teapot,
		Suzanne,
		Bunny,
		Dragon,
		Count
	};

	enum class Query : u8
	{
		Ray,
		Frustum,
		Count
	};

	static const char* GetItemsName( Items items );
	static LabModel    GetItemsModel( Items items );

	// Note: The items and both trees from scratch, the spheres from the seed
	void Build();

	// Note: Each sphere around its start, moving its leaf in the dynamic tree
	void MoveSpheres();

	// Note: The query on either tree, filling the results
	void RunQuery( const Bvh& tree );

	void DrawDepth( const Bvh& tree, u32 depth ) const;

	bool UsesDynamicTree() const { return m_bDynamic && m_Items == Items::Spheres; }

	u32   m_Ray      = 0;
	u32   m_Frustum  = 0;
	Items m_Items    = Items::Spheres;
	Query m_Query    = Query::Ray;
	int   m_Count    = 300;
	bool  m_bDynamic = false;
	bool  m_bMoving  = true;
	int   m_Depth    = 2;
	u32   m_Frame    = 0;

	std::vector<Vec3>   m_Starts;
	std::vector<Sphere> m_Spheres;
	std::vector<u32>    m_Leaves;
	StaticBvh           m_Static;
	DynamicBvh          m_Dynamic = DynamicBvh( 0.2f );

	// Note: The last update's results, for the window and the drawing
	BvhStats         m_Stats;
	u32              m_TreeDepth = 0;
	bool             m_bHit      = false;
	RayHit           m_Hit;
	u32              m_HitItem = 0;
	std::vector<u32> m_Found;
};
