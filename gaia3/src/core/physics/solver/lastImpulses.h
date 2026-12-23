#pragma once

#include <core/physics/solver/contactConstraintSolver.h>
#include <core/system/types.h>

#include <map>
#include <utility>
#include <vector>

class RigidBody;

// What each contact point was pushed with in the last step, for the same points to start the next one from
class LastImpulses
{
public:
	explicit LastImpulses( const std::vector<Contact>& contacts );

	// Note: All the contacts of the same two bodies, from that one to the last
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

		// Note: Of all its contacts together, as each one turns the same two bodies
		Vec3 turn = Vec3::V_Zero;
	};

	static const ContactImpulse* FindImpulse( const std::vector<PointImpulse>& points, const ContactFeature& feature );

	std::map<std::pair<const RigidBody*, const RigidBody*>, PairImpulses> m_Pairs;
};
