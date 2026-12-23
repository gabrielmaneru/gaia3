#include "drawList.h"

#include <core/gfx/material.h>
#include <core/gfx/renderer/rendererTypes.h>
#include <core/gfx/shader.h>
#include <core/math/mathHelpers.h>

#include <algorithm>
#include <cstring>
#include <unordered_map>
#include <utility>

namespace
{
// Note: The float's bits turned so they order as the floats do, negative ones included
u32 GetOrderedBits( float value )
{
	u32 bits = 0;
	std::memcpy( &bits, &value, sizeof( bits ) );
	return ( bits & 0x80000000u ) != 0 ? ~bits : bits | 0x80000000u;
}

// Note: Small numbers in order of first appearance, so the same scene sorts the same way every frame
class IdMap
{
public:
	u64 Get( const void* pointer )
	{
		const auto [it, bAdded] = m_Ids.try_emplace( pointer, static_cast<u64>( m_Ids.size() ) );
		return Min<u64>( it->second, 0xFFFFu );
	}

private:
	std::unordered_map<const void*, u64> m_Ids;
};

} // namespace

DrawableWriter::DrawableWriter( DrawList& list, const Renderable& renderable, u32 passMask )
    : m_List( list ), m_Renderable( renderable ), m_ModelMatrix( renderable.GetModelMatrix() ), m_PassMask( passMask )
{
}

void DrawableWriter::Add( u32 element, const MaterialEntry* material, const BoundingBox& bounds )
{
	if( material == nullptr )
		return;

	Drawable drawable;
	drawable.renderable = &m_Renderable;
	drawable.element    = element;
	drawable.material   = material;
	drawable.bucket     = material->IsAlphaTested() ? DrawBucket::Cutout : DrawBucket::Opaque;
	drawable.bounds     = bounds;
	drawable.model      = m_ModelMatrix;
	drawable.passMask   = m_PassMask;
	m_List.m_Drawables.push_back( drawable );
}

void DrawList::SetView( DrawPass pass, const Vec3& origin, const Vec3& forward )
{
	m_Views[static_cast<u32>( pass )] = View{ origin, forward };
}

void DrawList::Gather( const Renderable& renderable, u32 passMask )
{
	if( passMask == 0 )
		return;

	DrawableWriter writer( *this, renderable, passMask );
	renderable.GatherDrawables( writer );
}

void DrawList::Sort()
{
	IdMap shaderIds;
	IdMap materialIds;
	for( u32 pass = 0; pass < kPassCount; ++pass )
	{
		const View& view = m_Views[pass];

		// Note: The shadow pass draws every material with its one shader
		const bool bOneShader = pass == static_cast<u32>( DrawPass::Shadow );
		auto       getShader  = [bOneShader]( const MaterialEntry* material ) -> const void* {
			return bOneShader ? nullptr : material->shader.GetPointer();
		};

		std::vector<std::pair<u64, u32>> keyed[kBucketCount];
		for( u32 index = 0; index < m_Drawables.size(); ++index )
		{
			const Drawable& drawable = m_Drawables[index];
			if( ( drawable.passMask & ( 1u << pass ) ) == 0 )
				continue;

			// Note: Shader in the top 16 bits, material in the next 16, depth in the low 32
			const float depth = ( drawable.bounds.GetCenter() - view.origin ).Dot( view.forward );
			const u64   key   = shaderIds.Get( getShader( drawable.material ) ) << 48 | materialIds.Get( drawable.material ) << 32 | GetOrderedBits( depth );
			keyed[static_cast<u32>( drawable.bucket )].push_back( { key, index } );
		}

		DrawPassStats& stats = m_Stats[pass];
		stats                = DrawPassStats();

		// Note: The buckets draw one after the other, so a switch is counted across them too
		const MaterialEntry* previous = nullptr;
		for( u32 bucket = 0; bucket < kBucketCount; ++bucket )
		{
			// Note: Equal keys keep gathering order through the index, so the order never depends on the sort
			std::sort( keyed[bucket].begin(), keyed[bucket].end() );

			std::vector<u32>& queue = m_Queues[pass][bucket];
			queue.clear();
			for( const auto& [key, index] : keyed[bucket] )
			{
				const MaterialEntry* material = m_Drawables[index].material;
				stats.shaderSwitches += previous == nullptr || getShader( previous ) != getShader( material ) ? 1 : 0;
				stats.materialSwitches += previous != material ? 1 : 0;
				++stats.draws;
				previous = material;
				queue.push_back( index );
			}
		}
	}
}

const std::vector<u32>& DrawList::GetQueue( DrawPass pass, DrawBucket bucket ) const
{
	return m_Queues[static_cast<u32>( pass )][static_cast<u32>( bucket )];
}
