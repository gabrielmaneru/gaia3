#pragma once

#include <core/model/dofData.h>

#include <vector>

// Some of the dofs of a model, each one once and in order
class DofSet
{
public:
	// Note: Adding one that it already has changes nothing
	void Add( DofId id );

	// Note: Every dof of the bone
	void AddBone( u32 bone );

	bool Has( DofId id ) const;
	bool IsEmpty() const { return m_Ids.empty(); }
	u64  GetCount() const { return m_Ids.size(); }

	// Note: To go over them with a for
	std::vector<DofId>::const_iterator begin() const { return m_Ids.begin(); }
	std::vector<DofId>::const_iterator end() const { return m_Ids.end(); }

	// Note: The dofs that any of them has, and those that both have
	static DofSet GetUnion( const DofSet& first, const DofSet& second );
	static DofSet GetIntersection( const DofSet& first, const DofSet& second );

private:
	std::vector<DofId> m_Ids;
};
