#pragma once

#include <core/math/matrix.h>
#include <core/math/vector.h>
#include <core/system/types.h>

#include <vector>

class Entity;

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

// The triangles of a model, each one with three indices into positions
struct LabMesh
{
	std::vector<Vec3> positions;
	std::vector<u32>  indices;

	u32 GetTriangleCount() const { return static_cast<u32>( indices.size() / 3 ); }
};

// Note: Takes the triangles of the model's resource the first time, and keeps them. It is centered and scaled to fit in a box of 2 units. Empty
// when the file doesn't exist
const LabMesh& GetLabModel( LabModel model );

// Note: The positions of the model, transformed by matrix
std::vector<Vec3> GetLabModelPoints( const LabMesh& model, const Matrix44& matrix );

// Draws a LabModel with the renderer, in an entity of the level. debugDraw sends every triangle again each frame, which is too slow for the
// largest ones
class LabModelView
{
public:
	// Note: matrix moves the model that GetLabModel gives, and can't skew it. Call it every frame, and Hide when it isn't shown
	void Show( LabModel model, const Matrix44& matrix );
	void Hide();

	// Note: Call it when the scene closes, as the level removes its entities
	void Forget() { m_Entity = nullptr; }

private:
	Entity*  m_Entity = nullptr;
	LabModel m_Model  = LabModel::Count;
};
