#pragma once

#include <core/animation/blendSpace.h>
#include <core/system/resource.h>

#include <optional>
#include <string>
#include <string_view>
#include <vector>

enum class AnimParameterType : u8
{
	Number,
	Bool
};

// A value that the game sets, like the speed or whether it is on the ground
struct AnimParameter
{
	std::string       name;
	AnimParameterType type = AnimParameterType::Number;

	// Note: The one it starts with. A Bool is 0 or 1
	float value = 0.0f;
};

// Plays either a clip or a blend space
struct AnimState
{
	std::string name;

	// Note: Empty when it has a blend space
	std::string clip;
	bool        bLoop = true;

	BlendSpace blend;
	u32        blendParameter = 0;

	// Note: The moment of the step where the blend space starts. After another blend space it goes on with its step instead
	float startPhase = 0.0f;
};

enum class AnimComparison : u8
{
	IsTrue,
	IsFalse,
	Above,
	Below
};

struct AnimCondition
{
	u32            parameter  = 0;
	AnimComparison comparison = AnimComparison::IsTrue;
	float          value      = 0.0f;
};

struct AnimTransition
{
	static constexpr u32 kAnyState  = UINT32_MAX;
	static constexpr u32 kNoTrigger = UINT32_MAX;

	// Note: From any state means any but the one it goes to
	u32 from = kAnyState;
	u32 to   = 0;

	u32 trigger = kNoTrigger;

	// Note: All of them have to be true, also when it has a trigger
	std::vector<AnimCondition> conditions;

	float fadeSeconds = 0.2f;

	// Note: Waits for the end of the clip
	bool bAtEnd = false;

	// Note: Waits for one of these moments of the step, from 0 to 1. Empty when any is fine
	std::vector<float> phases;

	// Note: What the blend space uses instead of its parameter while it waits for them, as at speed 0 the step would never end
	std::optional<float> waitValue;
};

struct AnimStateMachineData
{
	static constexpr u32 kNotFound = UINT32_MAX;

	std::vector<AnimParameter> parameters;

	// Note: The names of things that happen once, like a jump
	std::vector<std::string> triggers;

	std::vector<AnimState>      states;
	std::vector<AnimTransition> transitions;
	u32                         startState = 0;

	u32 FindParameter( std::string_view name ) const;
	u32 FindTrigger( std::string_view name ) const;
	u32 FindState( std::string_view name ) const;
};

// A .statemachine file: the states of a character, and when it goes from one to another. It is written by hand
class AnimStateMachine : public Resource
{
	RTTI_DECLARE_RESOURCE( AnimStateMachine )
public:
	explicit AnimStateMachine( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: Returns false when the file isn't valid, for example when a state doesn't exist. The log says why. It doesn't know the model, so it
	// can't check the clips
	static bool ReadFile( std::string_view path, AnimStateMachineData& outData );

	// Note: The same, from the text of a file
	static bool ReadText( const std::string& text, AnimStateMachineData& outData );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	const AnimStateMachineData& GetData() const { return m_Data; }

private:
	AnimStateMachineData m_Data;
};
