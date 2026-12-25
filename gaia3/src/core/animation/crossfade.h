#pragma once

#include <core/animation/blendPlayer.h>
#include <core/animation/clipPlayer.h>

#include <optional>
#include <string>
#include <string_view>
#include <vector>

// Goes from one clip or blend space to another without a jump. The old ones keep playing while the newest fades in over them, and each one is
// dropped once a newer one covers it. So changing again in the middle of a fade doesn't jump either
class Crossfade
{
public:
	// Note: Starts from the beginning, except a blend space after another, which goes on with its step. The first one, and those without
	// fadeSeconds, show at once
	void Play( std::string_view clip, float fadeSeconds );
	void Play( const BlendSpace& space, float value, float fadeSeconds );

	// Note: Fades to the same as the newest, at the same moment, but with another mask
	void FadeToMask( const DofSet& mask, float fadeSeconds );

	// Note: Those of the newest. The older ones keep what they had. The first two are only for a clip, and the last two for a blend space
	void SetLoop( bool bLoop );
	void SetSpeed( float speed );
	void SetBlendValue( float value );
	void SetBlendPhase( float phase );

	// Note: Also only for a blend space. It goes on from the same value and moment of the step
	void SetBlendSpace( const BlendSpace& space );

	// Note: The newest only writes the dofs that are in it. One outside is like one that the clip doesn't have. Without a mask it writes all of
	// them, and with an empty one none
	void SetMask( const DofSet& mask );

	// Note: Ends the fade, to show exactly that moment of the newest clip. A blend space has no time to set, so it goes on from where it was
	void SetTime( double seconds, const AnimationLibrary& library );

	// Note: The clip and time of the newest, or an empty name and 0 when there is none or it is a blend space
	std::string_view GetClip() const;
	double           GetTime() const;

	// Note: Null when the newest isn't a blend space
	const BlendPlayer* GetBlendPlayer() const;

	// Note: The value that the whole pose is made for. In a fade it mixes the ones of all the entries, where a clip counts as 0, as it plays in
	// place. The value of only the newest is in GetBlendPlayer
	float GetPoseBlendValue() const;

	// Note: The speed of the clips doesn't change how long a fade takes
	void Advance( float deltaTime, const AnimationLibrary& library );

	// Note: Over what the pose already has. In a fade, a dof that a clip doesn't have goes toward the value that the pose has, so nothing jumps
	// when nobody writes it anymore
	void WritePose( const AnimationLibrary& library, AnimPose& pose ) const;

	// Note: From the oldest to the newest. A blend space counts as one, with an empty name
	u32                GetClipCount() const { return static_cast<u32>( m_Entries.size() ); }
	const std::string& GetClipName( u32 index ) const { return m_Entries[index].clip.GetClip(); }

	// Note: How much of the pose comes from it, from 0 to 1. All of them add up to 1
	float GetClipShare( u32 index ) const;

	// Note: How much of a dof comes from the entries that can write it, from 0 to 1. The rest is what the pose already had. An empty clip can't
	// write any
	float GetDofShare( DofId id ) const;

private:
	struct Entry
	{
		// Note: Only one of them plays
		ClipPlayer  clip;
		BlendPlayer blend;
		bool        bBlends = false;

		std::optional<DofSet> mask;

		float fadeSeconds = 0.0f;
		float fadeTime    = 0.0f;

		void Advance( float deltaTime, const AnimationLibrary& library );
		void WritePose( const AnimationLibrary& library, AnimPose& pose ) const;

		// Note: How much it covers the ones before it
		float GetWeight() const;
	};

	void AddEntry( Entry entry, float fadeSeconds );

	std::vector<Entry> m_Entries;
};
