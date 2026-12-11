#include "previewModelComponent.h"

#include <gfx/model.h>
#include <math/matrixTransforms.h>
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
}

void PreviewModelComponent::PrepareDraw()
{
	if( m_Model == nullptr || m_Skeleton == nullptr || m_Skeleton->IsEmpty() )
	{
		m_Pose.Clear();
		return;
	}

	const std::vector<MatrixPaletteData::Entry>& entries = m_Model->GetMatrixPalette().entries;
	m_Pose.matrices.resize( entries.size() );
	for( u64 i = 0; i < entries.size(); ++i )
	{
		const MatrixPaletteData::Entry& entry = entries[i];
		m_Pose.matrices[i]                    = entry.bone < m_Skeleton->GetBoneCount() ? m_Skeleton->GetObjectMatrix( entry.bone ) * entry.offset : Matrix44();
	}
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
	return GetMatrix44FromTransform( GetOwner()->GetTransform() );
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

void PreviewModelComponent::Draw( const DrawContext& context ) const
{
	if( m_Model != nullptr )
	{
		m_Model->Draw( context, GetShownMaterials(), &m_Pose );
	}
}

void PreviewModelComponent::DrawShadow( const DrawContext& context, const Shader& shadowShader ) const
{
	if( m_Model != nullptr )
	{
		m_Model->DrawShadow( context, GetShownMaterials(), shadowShader, &m_Pose );
	}
}

void PreviewModelComponent::DrawPick( const DrawContext& context, const Shader& pickShader ) const
{
	if( m_Model != nullptr )
	{
		m_Model->DrawPick( context, GetShownMaterials(), pickShader, &m_Pose );
	}
}
