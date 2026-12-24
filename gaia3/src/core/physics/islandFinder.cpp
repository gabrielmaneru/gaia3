#include "islandFinder.h"

#include <core/math/mathHelpers.h>
#include <core/physics/rigidBody.h>

IslandFinder::IslandFinder( const std::vector<RigidBody*>& bodies )
    : m_Bodies( bodies )
{
	for( u32 i = 0; i < m_Bodies.size(); ++i )
	{
		m_Bodies[i]->m_ListIndex = i;
		m_Links.push_back( i );
		m_StillTimes.push_back( m_Bodies[i]->m_StillTime );
	}
}

void IslandFinder::Join( const RigidBody* first, const RigidBody* second )
{
	const bool bFirst  = IsDynamic( first );
	const bool bSecond = IsDynamic( second );
	if( bFirst && bSecond )
	{
		// Note: Links to the body that is first in the list, so the islands keep the order of the bodies
		const u32 firstOfFirst                      = FindFirst( first->m_ListIndex );
		const u32 firstOfSecond                     = FindFirst( second->m_ListIndex );
		m_Links[Max( firstOfFirst, firstOfSecond )] = Min( firstOfFirst, firstOfSecond );
		return;
	}

	if( bFirst )
	{
		LimitStillTime( *first, second );
	}
	if( bSecond )
	{
		LimitStillTime( *second, first );
	}
}

void IslandFinder::LimitStillTime( const RigidBody& body, const RigidBody* other )
{
	if( other != nullptr && other->GetType() == BodyType::Kinematic )
	{
		m_StillTimes[body.m_ListIndex] = Min( m_StillTimes[body.m_ListIndex], other->m_StillTime );
	}
}

std::vector<Island> IslandFinder::GetIslands()
{
	std::vector<Island> islands;
	std::vector<u64>    islandOfFirst( m_Bodies.size(), 0 );
	for( u32 i = 0; i < m_Bodies.size(); ++i )
	{
		if( !IsDynamic( m_Bodies[i] ) )
			continue;

		// Note: The first body of an island always comes before the others
		const u32 first = FindFirst( i );
		if( first == i )
		{
			islandOfFirst[i] = islands.size();
			islands.push_back( Island{ {}, m_StillTimes[i] } );
		}
		Island& island = islands[islandOfFirst[first]];
		island.bodies.push_back( m_Bodies[i] );
		island.stillTime = Min( island.stillTime, m_StillTimes[i] );
	}
	return islands;
}

// Note: Returns false for a body that isn't in the list
bool IslandFinder::IsDynamic( const RigidBody* body ) const
{
	if( body == nullptr || body->GetType() != BodyType::Dynamic )
		return false;

	return body->m_ListIndex < m_Bodies.size() && m_Bodies[body->m_ListIndex] == body;
}

u32 IslandFinder::FindFirst( u32 index )
{
	while( m_Links[index] != index )
	{
		// Note: Each search shortens the links it passes, which makes the next ones faster
		m_Links[index] = m_Links[m_Links[index]];
		index          = m_Links[index];
	}
	return index;
}
