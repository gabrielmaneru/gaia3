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
	GetOwner()->AssignSkeleton();
	m_SkeletonModel.reset();
	m_Palette.Clear();
	m_PoseBuffer.Destroy();
}

void ModelComponent::Editor_OnPropertyChanged( std::string_view propertyName )
{
	ResolveResources();
}

void ModelComponent::Editor_DrawInspector()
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

void ModelComponent::PrepareDraw()
{
	const Model*    model    = GetModel();
	const Skeleton* skeleton = GetOwner()->GetSkeleton();
	if( model == nullptr || skeleton == nullptr )
	{
		m_Palette.Clear();
		m_PoseBuffer.Clear();
		return;
	}

	model->GetMatrixPaletteData().GetPalette( *skeleton, m_Palette );

	// Note: Once a frame, every pass and sub-mesh then only binds it
	m_PoseBuffer.Upload( m_Palette );
}

const Model* ModelComponent::GetModel() const
{
	return m_Model.Get().get();
}

const SkeletonData* ModelComponent::GetSkeletonData() const
{
	return GetModel() != nullptr && !GetModel()->GetSkeletonData().IsEmpty() ? &GetModel()->GetSkeletonData() : nullptr;
}

const MatrixPalette& ModelComponent::GetPalette() const
{
	return m_Palette.IsEmpty() && GetModel() != nullptr ? GetModel()->GetRestPalette() : m_Palette;
}

const PoseBuffer& ModelComponent::GetPoseBuffer() const
{
	return m_PoseBuffer.IsEmpty() && GetModel() != nullptr ? GetModel()->GetRestPoseBuffer() : m_PoseBuffer;
}

void ModelComponent::ResolveResources()
{
	ResourceManager& manager = App::GetSession().GetResourceManager();

	if( !m_Model.Resolve( manager ) )
	{
		GAIA_ERROR( "ModelComponent: failed to load {}", m_Model.GetName() );
	}

	// Note: Only another model starts the skeleton again, so changing the material keeps its pose
	if( m_Model.Get() != m_SkeletonModel )
	{
		GetOwner()->AssignSkeleton();
		m_SkeletonModel = m_Model.Get();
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

	return m_Model.Get()->GetPosedBounds( &GetPalette() ).Transformed( GetModelMatrix() );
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
		m_Model.Get()->GatherDrawables( writer, m_SubMeshOverrides, &GetPalette() );
	}
}

void ModelComponent::Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const
{
	if( m_Model.Get() != nullptr )
	{
		m_Model.Get()->Draw( context, drawable, pass, &GetPoseBuffer() );
	}
}

void ModelComponent::Editor_DrawPick( const DrawContext& context, const Shader& pickShader ) const
{
	if( m_bVisible && m_Model.Get() != nullptr )
	{
		m_Model.Get()->Editor_DrawPick( context, m_SubMeshOverrides, pickShader, &GetPoseBuffer() );
	}
}
