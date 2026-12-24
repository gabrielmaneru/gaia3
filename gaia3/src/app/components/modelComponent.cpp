#include "modelComponent.h"

#include <app/app.h>
#include <app/editor/inspector.h>
#include <app/scene/entity.h>
#include <core/gfx/model.h>
#include <core/math/conversions.h>
#include <core/system/log.h>

RTTI_DEFINE_COMP( ModelComponent,
                  RTTI_PROPERTY( m_Model ),
                  RTTI_PROPERTY( m_MaterialOverride ),
                  RTTI_PROPERTY( m_bVisible ) )

void ModelComponent::OnAddComponent()
{
	App::GetRenderer().RegisterRenderable( *this );
	ResolveModel();
}

void ModelComponent::OnRemoveComponent()
{
	App::GetRenderer().UnregisterRenderable( *this );

	// Note: The entity already doesn't find this component, so nothing uses the model after this
	GetOwner()->AssignSkeleton();
	GetOwner()->Trigger( ModelChanged() );
	m_Model.Release();
	m_MaterialOverride.Release();
	m_SubMeshOverrides.clear();
	m_Palette.Clear();
	m_PoseBuffer.Destroy();
}

void ModelComponent::Editor_OnPropertyChanged( std::string_view propertyName )
{
	ResolveModel();
}

void ModelComponent::Editor_DrawInspector()
{
	std::string modelName = m_Model.GetName();
	if( Inspector::EditResource( "Model", GetTypeId<Model>(), modelName ) )
	{
		SetModel( modelName );
	}

	auto isModelLibraryFn = [this]( std::string_view libraryName ) { return IsModelLibrary( libraryName ); };

	std::string overrideName = m_MaterialOverride.GetName();
	if( Inspector::EditResource( "MaterialOverride", GetTypeId<Material>(), overrideName, isModelLibraryFn ) )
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

	model->GetPaletteData().GetPalette( *skeleton, m_Palette );

	// Note: Uploaded once a frame, and then each pass and sub-mesh only binds it
	m_PoseBuffer.Upload( m_Palette );
}

const Model* ModelComponent::GetModel() const
{
	return m_Model.GetPointer();
}

const MatrixPalette& ModelComponent::GetPalette() const
{
	return m_Palette.IsEmpty() && GetModel() != nullptr ? GetModel()->GetRestPalette() : m_Palette;
}

const PoseBuffer& ModelComponent::GetPoseBuffer() const
{
	return m_PoseBuffer.IsEmpty() && GetModel() != nullptr ? GetModel()->GetRestPoseBuffer() : m_PoseBuffer;
}

void ModelComponent::ResolveModel()
{
	if( !App::GetSession().GetResourceManager().Resolve( m_Model ) )
	{
		GAIA_ERROR( "ModelComponent: failed to load {}", m_Model.GetName() );
	}

	// Note: The palette is of the old bones. The next draw computes it again
	m_Palette.Clear();
	m_PoseBuffer.Clear();

	GetOwner()->AssignSkeleton();
	GetOwner()->Trigger( ModelChanged() );
	ResolveMaterialOverride();
}

void ModelComponent::ResolveMaterialOverride()
{
	m_SubMeshOverrides.clear();

	if( m_MaterialOverride.GetName().empty() )
	{
		m_MaterialOverride.Release();
		return;
	}

	if( IsModelLibrary( m_MaterialOverride.GetName() ) )
	{
		GAIA_WARN( "ModelComponent: {} already uses material {}, clearing the override", m_Model.GetName(), m_MaterialOverride.GetName() );
		m_MaterialOverride.SetName( "" );
		return;
	}

	const bool bFound = App::GetSession().GetResourceManager().Resolve( m_MaterialOverride );
	if( !bFound || m_MaterialOverride.UsesFallback() )
	{
		GAIA_WARN( "ModelComponent: material {} is not available, using {}", m_MaterialOverride.GetName(), Material::kErrorName );
	}
	if( !bFound )
	{
		GAIA_ERROR( "ModelComponent: the {} material is not available either, so nothing draws in its place", Material::kErrorName );
		return;
	}

	if( GetModel() != nullptr )
	{
		m_SubMeshOverrides = GetModel()->FindMaterials( *m_MaterialOverride.Get() );
	}
}

bool ModelComponent::IsModelLibrary( std::string_view libraryName ) const
{
	// Note: "models/sponza" and "sponza" are the same library when both find the same file
	const shared<Material> library = App::GetSession().GetResourceManager().FindResource<Material>( libraryName );
	return library != nullptr && GetModel() != nullptr && GetModel()->UsesMaterialLibrary( *library );
}

Matrix44 ModelComponent::GetModelMatrix() const
{
	return GetMatrix44FromScaledTransform( GetOwner()->GetTransform() );
}

BoundingBox ModelComponent::GetWorldBoundingBox() const
{
	if( GetModel() == nullptr )
		return BoundingBox();

	return GetModel()->GetPosedBounds( GetPalette() ).Transformed( GetModelMatrix() );
}

bool ModelComponent::RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const
{
	return m_bVisible && GetModel() != nullptr && GetModel()->GetTriangles().RaycastWorld( ray, GetModelMatrix(), maxDistance, outHit, outTriangle );
}

void ModelComponent::SetModel( std::string_view modelName )
{
	if( m_Model.GetName() != modelName )
	{
		m_MaterialOverride.SetName( "" );
	}

	// Note: Keeps the old model alive until the skeleton stops using its bones
	const shared<Model> previous = m_Model.Get();
	m_Model.SetName( modelName );

	// Note: Without an entity yet, OnAddComponent finds the model later
	if( HasOwner() )
	{
		ResolveModel();
	}
}

bool ModelComponent::SetMaterialOverride( std::string_view libraryName )
{
	m_MaterialOverride.SetName( libraryName );

	// Note: Without an entity yet, OnAddComponent finds the material later
	if( HasOwner() )
	{
		ResolveMaterialOverride();
	}

	// Note: ResolveMaterialOverride removes an override that the model already uses
	return m_MaterialOverride.GetName() == libraryName;
}

void ModelComponent::GatherDrawables( DrawableWriter& writer ) const
{
	if( m_bVisible && GetModel() != nullptr )
	{
		GetModel()->GatherDrawables( writer, m_SubMeshOverrides, &GetPalette() );
	}
}

void ModelComponent::Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const
{
	if( GetModel() != nullptr )
	{
		GetModel()->Draw( context, drawable, pass, &GetPoseBuffer() );
	}
}

void ModelComponent::Editor_DrawPick( const DrawContext& context, const Shader& pickShader ) const
{
	if( m_bVisible && GetModel() != nullptr )
	{
		GetModel()->Editor_DrawPick( context, m_SubMeshOverrides, pickShader, &GetPoseBuffer() );
	}
}
