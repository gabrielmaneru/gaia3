#pragma once

#include <core/physics/solver/contactConstraintSolver.h>
#include <core/system/types.h>

#include <map>
#include <utility>
#include <vector>

class RigidBody;

// The impulses of the last step, for the same contact points to start the next step from
class LastImpulses
{
public:
	explicit LastImpulses( const std::vector<Contact>& contacts );

	// Note: For the contacts of the same two bodies, from firstContact to the last one
	void Restore( std::vector<Contact>& contacts, u64 firstContact ) const;

private:
	struct PointImpulse
	{
		ContactFeature feature;
		ContactImpulse impulse;
	};

	struct PairImpulses
	{
		std::vector<PointImpulse> points;

		// Note: For all the contacts of the two bodies together, as each one turns the same bodies
		Vec3 turn = Vec3::V_Zero;
	};

	static const ContactImpulse* FindImpulse( const std::vector<PointImpulse>& points, const ContactFeature& feature );

	std::map<std::pair<const RigidBody*, const RigidBody*>, PairImpulses> m_Pairs;
};
