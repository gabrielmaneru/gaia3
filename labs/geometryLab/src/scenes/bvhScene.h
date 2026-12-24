#pragma once

#include "labModels.h"
#include "labScene.h"

#include <core/math/spatial/dynamicBvh.h>
#include <core/math/geometry/raycast.h>
#include <core/math/spatial/staticBvh.h>
#include <core/math/shapes/sphere.h>
#include <core/math/shapes/triangle.h>

#include <vector>

// A bounding volume hierarchy of spheres or of the triangles of a model. It shows the boxes of the tree, fainter the deeper they are. The ones
// that a ray goes through are filled when they only have a few items, or when they are in the last levels that are drawn.
// For a frustum, green boxes are inside and filled, orange ones cross its sides
// and gray ones are outside
class BvhScene : public LabScene
{
public:
	BvhScene();

	const char* GetName() const override { return "Bounding volume hierarchy"; }

	void Close() override { m_ModelView.Forget(); }
	void Update() override;
	void DrawWindow() override;
	bool HasDetails() const override { return true; }
	void DrawDetails() override;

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

	// Note: One of the model's triangles, as large as the scene shows it
	Triangle GetModelTriangle( u32 triangle ) const;

	// Note: Makes the items and both trees again. The seed places the spheres
	void Build();

	// Note: How many levels of the tree are drawn, until the slider in Details changes it
	void ChooseLevels();

	// Note: Moves each sphere around its start, and its leaf in the dynamic tree
	void MoveSpheres();

	// Note: Runs the query on a tree and saves the results
	void RunQuery( const Bvh& tree );

	// Note: Only as many levels as chosen in Details, as a model with many triangles has too many boxes
	void DrawTree( const Bvh& tree ) const;

	bool UsesDynamicTree() const { return m_bDynamic && m_Items == Items::Spheres; }

	u32   m_Ray      = 0;
	u32   m_Frustum  = 0;
	Items m_Items    = Items::Spheres;
	Query m_Query    = Query::Ray;
	int   m_Count    = 100;
	bool  m_bDynamic = true;
	bool  m_bFilled  = true;
	int   m_Levels   = 0;
	u32   m_Frame    = 0;

	// Note: The points of the model
	std::vector<Vec3> m_Points;
	LabModelView      m_ModelView;

	std::vector<Vec3>   m_Starts;
	std::vector<Sphere> m_Spheres;
	std::vector<u32>    m_Leaves;
	StaticBvh           m_Static;
	DynamicBvh          m_Dynamic = DynamicBvh( 0.2f );

	// Note: The results of the last update, for the window and the drawing
	BvhStats         m_Stats;
	u32              m_TreeDepth = 0;
	bool             m_bHit      = false;
	RayHit           m_Hit;
	u32              m_HitItem = 0;
	std::vector<u32> m_Found;
};
