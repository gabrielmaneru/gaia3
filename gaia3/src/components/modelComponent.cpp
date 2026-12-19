#include "modelComponent.h"

#include <core/app.h>
#include <core/log.h>
#include <editor/inspector.h>
#include <gfx/material.h>
#include <gfx/model.h>
#include <math/conversions.h>
#include <scene/entity.h>

RTTI_DEFINE_COMP( ModelComponent,
                  RTTI_PROPERTY( m_Model ),
                  RTTI_PROPERTY( m_MaterialOverride ),
                  RTTI_PROPERTY( m_bVisible ) )

void ModelComponent::OnAddComponent()
{
	Renderable::Register();

	ResolveResources();
}

void ModelComponent::OnRemoveComponent()
{
	Renderable::Unregister();

	m_Model.Release();
	m_MaterialOverride.Release();
	m_SubMeshOverrides.clear();
	m_Skeleton.Clear();
	m_Pose.Clear();
	m_PoseBuffer.Destroy();
}

void ModelComponent::OnPropertyChanged( std::string_view propertyName )
{
	// Note: Another model starts again at rest
	if( propertyName == "m_Model" )
	{
		m_Skeleton.Clear();
	}

	ResolveResources();
}

void ModelComponent::PrepareDraw()
{
	const Model* model = GetModel();
	if( model == nullptr || m_Skeleton.IsEmpty() )
	{
		m_Pose.Clear();
		m_PoseBuffer.Clear();
		return;
	}

	const std::vector<MatrixPaletteData::Entry>& entries = model->GetMatrixPalette().entries;
	m_Pose.matrices.resize( entries.size() );
	for( u64 i = 0; i < entries.size(); ++i )
	{
		const MatrixPaletteData::Entry& entry = entries[i];
		m_Pose.matrices[i]                    = entry.bone < m_Skeleton.GetBoneCount() ? m_Skeleton.GetObjectMatrix( entry.bone ) * entry.offset : Matrix44();
	}

	// Note: Once a frame, every pass and sub-mesh then only binds it
	m_PoseBuffer.Upload( m_Pose );
}

void ModelComponent::DrawInspector()
{
	std::string modelName = m_Model.GetName();
	if( Inspector::EditResource( "Model", GetTypeId<Model>(), modelName ) )
	{
		SetModel( modelName );
	}

	const shared<Model>& model           = m_Model.Get();
	auto                 isModelsLibrary = [&model]( std::string_view libraryName ) {
		return model != nullptr && model->UsesMaterialLibrary( libraryName );
	};

	std::string overrideName = m_MaterialOverride.GetName();
	if( Inspector::EditResource( "MaterialOverride", GetTypeId<Material>(), overrideName, isModelsLibrary ) )
	{
		SetMaterialOverride( overrideName );
	}

	Inspector::EditBool( "Visible", m_bVisible );
}

const Model* ModelComponent::GetModel() const
{
	return m_Model.Get().get();
}

void ModelComponent::ResetSkeleton()
{
	if( GetModel() != nullptr )
	{
		m_Skeleton.Reset( GetModel()->GetSkeletonData() );
	}
}

void ModelComponent::ResolveResources()
{
	ResourceManager& manager = App::GetSession().GetResourceManager();

	if( !m_Model.Resolve( manager ) )
	{
		GAIA_ERROR( "ModelComponent: failed to load {}", m_Model.GetName() );
	}

	// Note: Only a new model resets the skeleton, so changing the material keeps its pose
	if( GetModel() == nullptr )
	{
		m_Skeleton.Clear();
	}
	else if( m_Skeleton.IsEmpty() )
	{
		m_Skeleton.Reset( GetModel()->GetSkeletonData() );
	}

	m_SubMeshOverrides.clear();

	if( m_MaterialOverride.GetName().empty() )
	{
		m_MaterialOverride.Release();
		return;
	}

	if( m_Model.Get() != nullptr && m_Model.Get()->UsesMaterialLibrary( m_MaterialOverride.GetName() ) )
	{
		GAIA_WARN( "ModelComponent: {} already uses material {}, clearing the override", m_Model.GetName(), m_MaterialOverride.GetName() );
		m_MaterialOverride.SetName( "" );
		return;
	}

	const Material* overrideLibrary = nullptr;
	if( m_MaterialOverride.Resolve( manager ) )
	{
		overrideLibrary = m_MaterialOverride.Get().get();
	}
	else
	{
		// Note: The error library stays loaded in the ResourceManager, so nothing here holds on to it
		overrideLibrary = Material::FindOrError( m_MaterialOverride.GetName(), "ModelComponent" ).get();
	}

	if( overrideLibrary != nullptr && m_Model.Get() != nullptr )
	{
		m_SubMeshOverrides = m_Model.Get()->FindMaterials( *overrideLibrary );
	}
}

Matrix44 ModelComponent::GetModelMatrix() const
{
	return GetMatrix44FromScaledTransform( GetOwner()->GetTransform() );
}

BoundingBox ModelComponent::GetWorldBoundingBox() const
{
	if( m_Model.Get() == nullptr )
		return BoundingBox();

	return m_Model.Get()->GetPosedBounds( &m_Pose ).Transformed( GetModelMatrix() );
}

bool ModelComponent::RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const
{
	return m_bVisible && m_Model.Get() != nullptr && m_Model.Get()->RaycastWorld( ray, GetModelMatrix(), maxDistance, outHit, outTriangle );
}

void ModelComponent::SetModel( std::string_view modelName )
{
	if( m_Model.GetName() != modelName )
	{
		m_MaterialOverride.SetName( "" );
		m_Skeleton.Clear();
	}

	m_Model.SetName( modelName );

	// Note: Before the component is on an entity, OnAddComponent resolves it instead
	if( HasOwner() )
	{
		ResolveResources();
	}
}

bool ModelComponent::SetMaterialOverride( std::string_view libraryName )
{
	m_MaterialOverride.SetName( libraryName );

	// Note: Before the component is on an entity, OnAddComponent resolves it instead
	if( HasOwner() )
	{
		ResolveResources();
	}

	// Note: ResolveResources clears an override the model already uses
	return m_MaterialOverride.GetName() == libraryName;
}

void ModelComponent::GatherDrawables( DrawableWriter& writer ) const
{
	if( m_bVisible && m_Model.Get() != nullptr )
	{
		m_Model.Get()->GatherDrawables( writer, m_SubMeshOverrides, &m_Pose );
	}
}

void ModelComponent::Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const
{
	if( m_Model.Get() != nullptr )
	{
		m_Model.Get()->Draw( context, drawable, pass, &m_PoseBuffer );
	}
}

void ModelComponent::DrawPick( const DrawContext& context, const Shader& pickShader ) const
{
	if( m_bVisible && m_Model.Get() != nullptr )
	{
		m_Model.Get()->DrawPick( context, m_SubMeshOverrides, pickShader, &m_PoseBuffer );
	}
}
