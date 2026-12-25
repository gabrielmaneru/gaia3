#pragma once

#include <core/animation/crossfade.h>

#include <string>
#include <string_view>

// Plays a clip on one bone and everything under it, over what the base wrote. For example, waving with one arm while running. It fades from the
// base and back to it, so the base can change at any moment without the layer knowing
class AnimationLayer
{
public:
	AnimationLayer();

	// Note: Starts the clip from the beginning, except when only the bone changes, which goes on from the same moment. One that doesn't loop
	// fades out by itself and ends with the clip, and each of its fades takes at most half of it. Without that clip or bone it stops
	void Play( std::string_view clip, std::string_view bone, bool bLoop, float fadeSeconds, const AnimationLibrary& library, const SkeletonData& skeletonData );
	void Stop( float fadeSeconds );

	// Note: False since it starts to fade out, though it can still be seen
	bool IsPlaying() const { return !m_Crossfade.GetClip().empty(); }

	// Note: Those of the last Play
	const std::string& GetClip() const { return m_Clip; }
	const std::string& GetBone() const { return m_Bone; }

	// Note: How much of that bone comes from the layer, from 0 to 1. The rest comes from the base
	float GetShare( u32 bone ) const { return m_Crossfade.GetDofShare( GetDofId( bone, DofKind::Rotation ) ); }

	// Note: The bone is found again by its name, as the model can be loaded again while it plays
	void Advance( float deltaTime, const AnimationLibrary& library, const SkeletonData& skeletonData );

	// Note: Over what the base wrote. When nothing of the layer is seen, it writes nothing
	void WritePose( const AnimationLibrary& library, AnimationPose& pose ) const { m_Crossfade.WritePose( library, pose ); }

private:
	std::string m_Clip;
	std::string m_Bone;
	bool        m_bLoop       = true;
	float       m_FadeSeconds = 0.0f;

	// Note: The base is an empty clip, which writes nothing
	Crossfade m_Crossfade;
};
