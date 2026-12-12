#include "previewModelComponent.h"

#include <gfx/model.h>
#include <math/conversions.h>
#include <scene/entity.h>

#include <algorithm>

RTTI_DEFINE_COMP( PreviewModelComponent )

void PreviewModelComponent::OnAddComponent()
{
	Renderable::Register();
}

void PreviewModelComponent::OnRemoveComponent()
{
	Renderable::Unregister();
	m_Model.reset();
	m_Skeleton = nullptr;
	m_Pose.Clear();
	m_PoseBuffer.Destroy();
}

void PreviewModelComponent::PrepareDraw()
{
	if( m_Model == nullptr || m_Skeleton == nullptr || m_Skeleton->IsEmpty() )
	{
		m_Pose.Clear();
		m_PoseBuffer.Clear();
		return;
	}

	const std::vector<MatrixPaletteData::Entry>& entries = m_Model->GetMatrixPalette().entries;
	m_Pose.matrices.resize( entries.size() );
	for( u64 i = 0; i < entries.size(); ++i )
	{
		const MatrixPaletteData::Entry& entry = entries[i];
		m_Pose.matrices[i]                    = entry.bone < m_Skeleton->GetBoneCount() ? m_Skeleton->GetObjectMatrix( entry.bone ) * entry.offset : Matrix44();
	}

	// Note: Once a frame, every pass and sub-mesh then only binds it
	m_PoseBuffer.Upload( m_Pose );
}

std::vector<const MaterialEntry*> PreviewModelComponent::GetShownMaterials() const
{
	if( std::find( m_bHiddenSubMeshes.begin(), m_bHiddenSubMeshes.end(), true ) == m_bHiddenSubMeshes.end() )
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

	return m_Model->GetPosedBounds( &m_Pose ).Transformed( GetModelMatrix() );
}

bool PreviewModelComponent::RaycastWorld( const Ray& ray, float maxDistance, RayHit& outHit, u32& outTriangle ) const
{
	return m_Model != nullptr && m_Model->RaycastWorld( ray, GetModelMatrix(), maxDistance, outHit, outTriangle );
}

void PreviewModelComponent::GatherDrawables( DrawableWriter& writer ) const
{
	if( m_Model != nullptr )
	{
		m_Model->GatherDrawables( writer, GetShownMaterials(), &m_Pose );
	}
}

void PreviewModelComponent::Draw( const DrawContext& context, const Drawable& drawable, DrawPass pass ) const
{
	if( m_Model != nullptr )
	{
		m_Model->Draw( context, drawable, pass, &m_PoseBuffer );
	}
}

void PreviewModelComponent::DrawPick( const DrawContext& context, const Shader& pickShader ) const
{
	if( m_Model != nullptr )
	{
		m_Model->DrawPick( context, GetShownMaterials(), pickShader, &m_PoseBuffer );
	}
}
