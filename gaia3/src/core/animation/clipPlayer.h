#pragma once

#include <core/animation/animationPose.h>
#include <core/model/animationClip.h>

#include <string>
#include <string_view>

// Plays one clip. It only keeps the clip's name and looks for it in the library each time, so the model can be loaded again while it plays
class ClipPlayer
{
public:
	// Note: Starts from the beginning. With an empty name, or one that the library doesn't have, it doesn't write any dof
	void               SetClip( std::string_view name );
	const std::string& GetClip() const { return m_Clip; }

	void SetLoop( bool bLoop ) { m_bLoop = bLoop; }

	// Note: A negative speed plays backwards
	void SetSpeed( float speed ) { m_Speed = speed; }

	// Note: In seconds since the start of the clip. Outside the clip, a loop goes around and the others stay at the nearest end. Without a clip,
	// setting it does nothing
	void   SetTime( double seconds, const AnimationLibrary& library );
	double GetTime() const { return m_Time; }

	void Advance( float deltaTime, const AnimationLibrary& library );

	// Note: Over what the pose already has. Only the dofs that the clip animates
	void WritePose( const AnimationLibrary& library, AnimationPose& pose ) const;

private:
	const AnimationClip* FindClip( const AnimationLibrary& library ) const;

	std::string m_Clip;
	bool        m_bLoop = true;
	float       m_Speed = 1.0f;
	double      m_Time  = 0.0;
};
