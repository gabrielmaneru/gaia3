#include "lastImpulses.h"

#include <core/math/mathHelpers.h>

LastImpulses::LastImpulses( const std::vector<Contact>& contacts )
{
	for( const Contact& contact : contacts )
	{
		PairImpulses& pair = m_Pairs[{ contact.first, contact.second }];
		pair.turn += contact.turnImpulse;
		for( u32 i = 0; i < contact.manifold.pointCount; ++i )
		{
			pair.points.push_back( { contact.manifold.points[i].feature, contact.impulses[i] } );
		}
	}
}

void LastImpulses::Restore( std::vector<Contact>& contacts, u64 firstContact ) const
{
	if( firstContact >= contacts.size() )
		return;

	const auto found = m_Pairs.find( { contacts[firstContact].first, contacts[firstContact].second } );
	if( found == m_Pairs.end() )
		return;

	const PairImpulses& pair      = found->second;
	const float         turnShare = 1.0f / static_cast<float>( contacts.size() - firstContact );

	float pushLeft = 0.0f;
	for( const PointImpulse& point : pair.points )
	{
		pushLeft += point.impulse.normal;
	}

	std::vector<ContactImpulse*> newImpulses;
	for( u64 i = firstContact; i < contacts.size(); ++i )
	{
		Contact& contact    = contacts[i];
		contact.turnImpulse = pair.turn * Scalar( turnShare );
		for( u32 k = 0; k < contact.manifold.pointCount; ++k )
		{
			const ContactPoint&   point = contact.manifold.points[k];
			const ContactImpulse* last  = FindImpulse( pair.points, point.feature );
			if( last != nullptr )
			{
				contact.impulses[k] = *last;
				pushLeft -= last->normal;
			}
			else if( point.depth >= 0.0f )
			{
				newImpulses.push_back( &contact.impulses[k] );
			}
		}
	}

	// Note: Parts that are new, as a round edge gives other corners while it turns, share what the ones gone pushed with
	for( ContactImpulse* impulse : newImpulses )
	{
		impulse->normal = Max( pushLeft, 0.0f ) / static_cast<float>( newImpulses.size() );
	}
}

const ContactImpulse* LastImpulses::FindImpulse( const std::vector<PointImpulse>& points, const ContactFeature& feature )
{
	const ContactImpulse* found = nullptr;
	for( const PointImpulse& point : points )
	{
		found = point.feature == feature ? &point.impulse : found;
	}
	return found;
}
