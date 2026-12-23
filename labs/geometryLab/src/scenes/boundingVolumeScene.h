#pragma once

#include "labModels.h"
#include "labScene.h"

#include <core/math/matrix.h>
#include <core/math/shapes/axisAlignedBox.h>
#include <core/math/shapes/orientedBox.h>
#include <core/math/shapes/sphere.h>
#include <core/math/vector.h>
#include <core/utils/color.h>

#include <vector>

// A cloud of points and the volumes each method builds around it, side by side
class BoundingVolumeScene : public LabScene
{
public:
	BoundingVolumeScene();

	const char* GetName() const override { return "Bounding volumes"; }
	const char* GetDescription() const override;

	void Update() override;
	void DrawWindow() override;

private:
	enum class Cloud : u8
	{
		Cube,
		ThinCloud,
		SphereSurface,
		Blob,
		Teapot,
		Suzanne,
		Bunny,
		Dragon,
		Count
	};

	enum class Volume : u8
	{
		BoxCenterSphere,
		RitterSphere,
		PrincipalAxisSphere,
		IterativeSphere,
		AxisAlignedBox,
		OrientedBox,
		Count
	};

	static const char*  GetCloudName( Cloud cloud );
	static bool         IsModel( Cloud cloud ) { return cloud >= Cloud::Teapot; }
	static LabModel     GetCloudModel( Cloud cloud );
	static const char*  GetVolumeName( Volume volume );
	static const Color& GetVolumeColor( Volume volume );

	// Note: The cloud around the origin, before its handle moves it. A model's cloud is its vertices
	void MakeCloud();

	// Note: The volumes around the moved points, only when the cloud or its handle changed, as a model has many
	void Measure( const Matrix44& matrix );

	u32               m_Handle = 0;
	Cloud             m_Cloud  = Cloud::ThinCloud;
	int               m_Count  = 200;
	u32               m_Seed   = 1;
	std::vector<Vec3> m_Points;

	// Note: The last measure, kept while nothing changes
	bool              m_bMeasured = false;
	Matrix44          m_Measured;
	std::vector<Vec3> m_MovedPoints;
	Sphere            m_Spheres[4];
	AxisAlignedBox    m_Box;
	OrientedBox       m_OrientedBox;

	bool m_bShown[static_cast<u32>( Volume::Count )] = { true, true, true, true, false, true };

	// Note: A sphere's radius or a box's volume, for the window
	float m_Sizes[static_cast<u32>( Volume::Count )] = {};
};
