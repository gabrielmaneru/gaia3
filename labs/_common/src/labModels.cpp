#include "labModels.h"

#include <app/app.h>
#include <app/components/modelComponent.h>
#include <app/scene/level.h>
#include <core/gfx/model.h>
#include <core/math/conversions.h>
#include <core/math/mathHelpers.h>
#include <core/math/matrixTransforms.h>
#include <core/system/resourceManager.h>

namespace
{
// Note: What makes the longest side of the model 2 units long
float GetFitScale( const BoundingBox& bounds )
{
	const Vec3 size = bounds.GetSize();
	return 2.0f / Max( size.x, Max( size.y, size.z ) );
}

const char* GetFileName( LabModel model )
{
	switch( model )
	{
	case LabModel::Cylinder:
		return "cylinder";
	case LabModel::Teapot:
		return "teapot";
	case LabModel::Suzanne:
		return "suzanne";
	case LabModel::Bunny:
		return "bunny";
	case LabModel::Dragon:
		return "dragon";
	case LabModel::Count:
		break;
	}
	return "";
}
} // namespace

const char* GetLabModelName( LabModel model )
{
	switch( model )
	{
	case LabModel::Cylinder:
		return "Cylinder";
	case LabModel::Teapot:
		return "Teapot";
	case LabModel::Suzanne:
		return "Suzanne";
	case LabModel::Bunny:
		return "Stanford bunny";
	case LabModel::Dragon:
		return "Stanford dragon";
	case LabModel::Count:
		break;
	}
	return "";
}

const LabMesh& GetLabModel( LabModel model )
{
	static LabMesh meshes[static_cast<u32>( LabModel::Count )];
	static bool    bLoaded[static_cast<u32>( LabModel::Count )] = {};

	const u32 index = static_cast<u32>( model );
	if( bLoaded[index] )
		return meshes[index];

	bLoaded[index] = true;
	LabMesh& mesh  = meshes[index];

	const shared<Model> resource = App::GetSession().GetResourceManager().FindResource<Model>( GetFileName( model ), true );
	if( resource == nullptr || resource->GetBounds().IsEmpty() )
		return mesh;

	const Vec3  center = resource->GetBounds().GetCenter();
	const float scale  = GetFitScale( resource->GetBounds() );
	mesh.indices       = resource->GetTriangles().GetIndices();
	for( const Vec3& position : resource->GetTriangles().GetPositions() )
	{
		mesh.positions.push_back( ( position - center ) * Scalar( scale ) );
	}
	return mesh;
}

std::vector<Vec3> GetLabModelPoints( const LabMesh& model, const Matrix44& matrix )
{
	std::vector<Vec3> points;
	points.reserve( model.positions.size() );
	for( const Vec3& position : model.positions )
	{
		points.push_back( TransformPoint( matrix, position ) );
	}
	return points;
}

void LabModelView::Show( LabModel model, const Matrix44& matrix )
{
	if( m_Entity == nullptr )
	{
		m_Entity = App::GetSession().GetCurrentLevel()->CreateEntity( "Model" );
		m_Entity->AddComponent<ModelComponent>();
		m_Model = LabModel::Count;
	}

	ModelComponent& component = *m_Entity->GetComponent<ModelComponent>();
	if( model != m_Model )
	{
		m_Model = model;
		component.SetModel( GetFileName( model ) );
		component.SetMaterialOverride( "lab_static" );
	}
	component.SetVisible( true );

	// Note: The file has the model with another size and center
	const BoundingBox bounds = component.GetModel() != nullptr ? component.GetModel()->GetBounds() : BoundingBox();
	if( bounds.IsEmpty() )
		return;

	const float     fitScale  = GetFitScale( bounds );
	ScaledTransform transform = GetScaledTransformFromMatrix44( matrix );
	transform.position        = TransformPoint( matrix, bounds.GetCenter() * Scalar( -fitScale ) );
	transform.scale *= Scalar( fitScale );
	m_Entity->SetTransform( transform );
}

void LabModelView::Hide()
{
	if( m_Entity != nullptr )
	{
		m_Entity->GetComponent<ModelComponent>()->SetVisible( false );
	}
}
