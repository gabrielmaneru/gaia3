#pragma once

#include <core/math/matrix.h>
#include <core/model/modelDrawData.h>
#include <core/system/types.h>
#include <core/utils/color.h>

#include <vector>

enum class LabModel : u8
{
	Cylinder,
	Teapot,
	Suzanne,
	Bunny,
	Dragon,
	Count
};

const char* GetLabModelName( LabModel model );

// Note: Loaded from the labs' shared assets on first use and kept, centered and scaled to fit a box 2 units across. Empty when
// its file is missing
const ModelDrawData& GetLabModel( LabModel model );

// Note: The model's positions moved by matrix
std::vector<Vec3> GetLabModelPoints( const ModelDrawData& model, const Matrix44& matrix );

// Note: Solid triangles lit from above, so a dense model still shows its shape. The highlighted triangle, unless
// kNoTriangle, is drawn in highlight instead
constexpr u32 kNoTriangle = ~0u;
void          DrawLabModel( const ModelDrawData& model, const std::vector<Vec3>& points, const Color& color, u32 highlighted = kNoTriangle, const Color& highlight = Color::V_Yellow );
