#include "previewModelComponent.h"

#include <app/app.h>
#include <app/scene/entity.h>
#include <core/gfx/model.h>
#include <core/math/conversions.h>
#include <core/utils/containers.h>

RTTI_DEFINE_COMP( PreviewModelComponent )

void PreviewModelComponent::OnAddComponent()
{
	App::GetRenderer().RegisterRenderable( *this );
}

void PreviewModelComponent::OnRemoveComponent()
{
	App::GetRenderer().UnregisterRenderable( *this );
	m_Model.reset();
	m_Skeleton = nullptr;
	m_Palette.Clear();
	m_PoseBuffer.Destroy();
}

void PreviewModelComponent::PrepareDraw()
{
	if( m_Model == nullptr || m_Skeleton == nullptr || m_Skeleton->IsEmpty() )
	{
		m_Palette.Clear();
		m_PoseBuffer.Clear();
		return;
	}

	m_Model->GetPaletteData().GetPalette( *m_Skeleton, m_Palette );

	// Note: Uploaded once a frame, and then each pass and sub-mesh only binds it
	m_PoseBuffer.Upload( m_Palette );
}

std::vector<const MaterialEntry*> PreviewModelComponent::GetShownMaterials() const
{
	if( !Contains( m_bHiddenSubMeshes, true ) )
		return {};

	std::vector<const MaterialEntry*> materials = m_Model->GetMaterials();
	for( u64 i = 0; i < materials.size() && i < m_bHiddenSubMeshes.size(); ++i )
	{
		if( m_bHiddenSubMeshes[i] )
		{
			materials[i] = nullptr;
		}
	}
	return materials;
}

Matrix44 PreviewModelComponent::GetModelMatrix() const
{
	return GetMatrix44FromScaledTransform( GetOwner()->GetTransform() );
}

BoundingBox PreviewModelComponent::GetWorldBoundingBox() const
{
	if( m_Model == nullptr )
		return BoundingBox();

	return m_Model->GetPosedBounds( m_Palette ).Transformed( GetModelMatrix() );
}

bool PreviewModelComponent::RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const
{
	return m_Model != nullptr && m_Model->GetTriangles().RaycastWorld( ray, GetModelMatrix(), maxDistance, outHit, outTriangle );
}

void PreviewModelComponent::GatherDrawables( DrawableWriter& writer ) const
{
	if( m_Model != nullptr )
	{
		m_Model->GatherDrawables( writer, GetShownMaterials(), &m_Palette );
	}
}

void PreviewModelComponent::Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const
{
	if( m_Model != nullptr )
	{
		m_Model->Draw( context, drawable, pass, &m_PoseBuffer );
	}
}

void PreviewModelComponent::Editor_DrawPick( const DrawContext& context, const Shader& pickShader ) const
{
	if( m_Model != nullptr )
	{
		m_Model->Editor_DrawPick( context, GetShownMaterials(), pickShader, &m_PoseBuffer );
	}
}
