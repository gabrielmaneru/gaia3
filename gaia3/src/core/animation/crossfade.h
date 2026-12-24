#pragma once

#include <core/animation/clipPlayer.h>

#include <string>
#include <string_view>
#include <vector>

// Goes from one clip to another without a jump. The old clips keep playing while the newest fades in over them, and each one is dropped once a
// newer one covers it. So changing again in the middle of a fade doesn't jump either
class Crossfade
{
public:
	// Note: Starts the clip from its beginning. The first one, and those without fadeSeconds, show at once
	void Play( std::string_view clip, float fadeSeconds );

	// Note: Those of the newest clip. The older ones keep what they had, and without clips they do nothing
	void SetLoop( bool bLoop );
	void SetSpeed( float speed );

	// Note: Ends the fade, to show exactly that moment of the newest clip
	void SetTime( double seconds, const AnimationLibrary& library );

	// Note: The clip and time of the newest, or an empty name and 0 without clips
	std::string_view GetClip() const;
	double           GetTime() const;

	// Note: The speed of the clips doesn't change how long a fade takes
	void Advance( float deltaTime, const AnimationLibrary& library );

	void GetPose( const AnimationLibrary& library, const SkeletonData& skeletonData, SkeletonPose& outPose ) const;

	// Note: From the oldest to the newest
	u32                GetClipCount() const { return static_cast<u32>( m_Layers.size() ); }
	const std::string& GetClipName( u32 index ) const { return m_Layers[index].player.GetClip(); }

	// Note: How much of the pose comes from it, from 0 to 1. All of them add up to 1
	float GetClipShare( u32 index ) const;

private:
	struct Layer
	{
		ClipPlayer player;
		float      fadeSeconds = 0.0f;
		float      fadeTime    = 0.0f;

		// Note: How much it covers the ones before it
		float GetWeight() const;
	};

	std::vector<Layer> m_Layers;
};
