#include "previewModelComponent.h"

#include <gfx/model.h>
#include <scene/entity.h>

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

Matrix44 PreviewModelComponent::GetModelMatrix() const
{
	return GetOwner()->GetTransform().ToMatrix44();
}

void PreviewModelComponent::Draw( const DrawContext& context ) const
{
	if( m_Model != nullptr )
	{
		m_Model->Draw( context, {}, &m_Pose );
	}
}

void PreviewModelComponent::DrawShadow( const DrawContext& context, const Shader& shadowShader ) const
{
	if( m_Model != nullptr )
	{
		m_Model->DrawShadow( context, {}, shadowShader, &m_Pose );
	}
}

void PreviewModelComponent::DrawPick( const DrawContext& context, const Shader& pickShader ) const
{
	if( m_Model != nullptr )
	{
		m_Model->DrawPick( context, {}, pickShader, &m_Pose );
	}
}
