#pragma once

#include <core/animation/blendPlayer.h>
#include <core/animation/clipPlayer.h>

#include <string>
#include <string_view>
#include <vector>

// Goes from one clip or blend space to another without a jump. The old ones keep playing while the newest fades in over them, and each one is
// dropped once a newer one covers it. So changing again in the middle of a fade doesn't jump either
class Crossfade
{
public:
	// Note: Starts from the beginning. The first one, and those without fadeSeconds, show at once
	void Play( std::string_view clip, float fadeSeconds );
	void Play( const BlendSpace& space, float value, float fadeSeconds );

	// Note: Those of the newest. The older ones keep what they had. The first two are only for a clip, and the last one for a blend space
	void SetLoop( bool bLoop );
	void SetSpeed( float speed );
	void SetBlendValue( float value );

	// Note: Ends the fade, to show exactly that moment of the newest clip. A blend space has no time to set, so it goes on from where it was
	void SetTime( double seconds, const AnimationLibrary& library );

	// Note: The clip and time of the newest, or an empty name and 0 when there is none or it is a blend space
	std::string_view GetClip() const;
	double           GetTime() const;

	// Note: Null when the newest isn't a blend space
	const BlendPlayer* GetBlendPlayer() const;

	// Note: The speed of the clips doesn't change how long a fade takes
	void Advance( float deltaTime, const AnimationLibrary& library );

	void GetPose( const AnimationLibrary& library, const SkeletonData& skeletonData, SkeletonPose& outPose ) const;

	// Note: From the oldest to the newest. A blend space counts as one, with an empty name
	u32                GetClipCount() const { return static_cast<u32>( m_Layers.size() ); }
	const std::string& GetClipName( u32 index ) const { return m_Layers[index].clip.GetClip(); }

	// Note: How much of the pose comes from it, from 0 to 1. All of them add up to 1
	float GetClipShare( u32 index ) const;

private:
	struct Layer
	{
		// Note: Only one of them plays
		ClipPlayer  clip;
		BlendPlayer blend;
		bool        bBlends = false;

		float fadeSeconds = 0.0f;
		float fadeTime    = 0.0f;

		void Advance( float deltaTime, const AnimationLibrary& library );
		void GetPose( const AnimationLibrary& library, const SkeletonData& skeletonData, SkeletonPose& outPose ) const;

		// Note: How much it covers the ones before it
		float GetWeight() const;
	};

	void AddLayer( Layer layer, float fadeSeconds );

	std::vector<Layer> m_Layers;
};
