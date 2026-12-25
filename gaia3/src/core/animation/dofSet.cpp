#include "dofSet.h"

#include <core/utils/containers.h>

#include <algorithm>

void DofSet::Add( DofId id )
{
	const auto place = std::lower_bound( m_Ids.begin(), m_Ids.end(), id );
	if( place == m_Ids.end() || *place != id )
	{
		m_Ids.insert( place, id );
	}
}

void DofSet::AddBone( u32 bone )
{
	for( const DofKind kind : kDofKinds )
	{
		Add( GetDofId( bone, kind ) );
	}
}

bool DofSet::Has( DofId id ) const
{
	return std::binary_search( m_Ids.begin(), m_Ids.end(), id );
}

DofSet DofSet::GetUnion( const DofSet& first, const DofSet& second )
{
	DofSet both = first;
	both.m_Ids.insert( both.m_Ids.end(), second.m_Ids.begin(), second.m_Ids.end() );
	SortUnique( both.m_Ids );
	return both;
}

DofSet DofSet::GetIntersection( const DofSet& first, const DofSet& second )
{
	DofSet common;
	for( const DofId id : first )
	{
		if( second.Has( id ) )
		{
			common.m_Ids.push_back( id );
		}
	}
	return common;
}
