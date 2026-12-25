#include "inspector.h"

#include <app/app.h>
#include <core/math/mathHelpers.h>
#include <core/model/skeletonData.h>
#include <core/physics/collisionFlags.h>

#include <glad/glad.h>
#include <core/math/conversions.h>
#include <imgui.h>
#include <imgui_internal.h>

#include <cfloat>
#include <cstdint>
#include <cstring>

namespace
{
constexpr const char* kNoResourceLabel = "None";

u32 GetCallbackTexture( const ImDrawCmd* command )
{
	return static_cast<u32>( reinterpret_cast<intptr_t>( command->UserCallbackData ) );
}

// Note: Depth textures are set to compare and only have a red channel, so this shows their depth as gray
void ShowDepthAsGray( const ImDrawList*, const ImDrawCmd* command )
{
	const GLint gray[] = { GL_RED, GL_RED, GL_RED, GL_ONE };
	glBindTexture( GL_TEXTURE_2D, GetCallbackTexture( command ) );
	glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE );
	glTexParameteriv( GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_RGBA, gray );
}

void RestoreDepthCompare( const ImDrawList*, const ImDrawCmd* command )
{
	const GLint channels[] = { GL_RED, GL_GREEN, GL_BLUE, GL_ALPHA };
	glBindTexture( GL_TEXTURE_2D, GetCallbackTexture( command ) );
	glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE );
	glTexParameteriv( GL_TEXTURE_2D, GL_TEXTURE_SWIZZLE_RGBA, channels );
}

// Note: Shows m_Health as Health
std::string GetDisplayName( std::string_view propertyName )
{
	return std::string( propertyName.starts_with( "m_" ) ? propertyName.substr( 2 ) : propertyName );
}

bool IsVector( const Json::Value& value )
{
	if( !value.isObject() || value.size() < 2 || value.size() > 4 )
		return false;

	for( const std::string& memberName : value.getMemberNames() )
	{
		const bool bIsVectorMember = memberName == "x" || memberName == "y" || memberName == "z" || memberName == "w";
		if( !bIsVectorMember || !value[memberName].isNumeric() )
			return false;
	}

	return true;
}

bool EditVector( const char* label, Json::Value& value )
{
	constexpr const char* kMembers[] = { "x", "y", "z", "w" };

	float      components[4] = {};
	const auto count         = static_cast<int>( value.size() );
	for( int i = 0; i < count; ++i )
	{
		components[i] = value[kMembers[i]].asFloat();
	}

	Inspector::PropertyLabel( label );
	if( !ImGui::DragScalarN( Inspector::HiddenLabel( label ).c_str(), ImGuiDataType_Float, components, count, 0.1f ) )
		return false;

	for( int i = 0; i < count; ++i )
	{
		value[kMembers[i]] = components[i];
	}

	return true;
}

bool IsColor( const Json::Value& value )
{
	if( !value.isObject() || value.size() != 4 )
		return false;

	for( const char* memberName : { "r", "g", "b", "a" } )
	{
		if( !value.isMember( memberName ) || !value[memberName].isNumeric() )
			return false;
	}

	return true;
}

// Note: Values above 1, like the ones of a light, can be edited as numbers
bool EditColor( const char* label, Json::Value& value )
{
	float components[4] = { value["r"].asFloat(), value["g"].asFloat(), value["b"].asFloat(), value["a"].asFloat() };
	Inspector::PropertyLabel( label );
	if( !ImGui::ColorEdit4( Inspector::HiddenLabel( label ).c_str(), components, ImGuiColorEditFlags_Float | ImGuiColorEditFlags_HDR ) )
		return false;

	value["r"] = components[0];
	value["g"] = components[1];
	value["b"] = components[2];
	value["a"] = components[3];
	return true;
}

bool EditJson( const std::string& label, Json::Value& value )
{
	if( IsColor( value ) )
	{
		return EditColor( label.c_str(), value );
	}

	if( IsVector( value ) )
	{
		return EditVector( label.c_str(), value );
	}

	if( value.isObject() )
	{
		bool bChanged = false;
		if( ImGui::TreeNodeEx( label.c_str(), ImGuiTreeNodeFlags_DefaultOpen ) )
		{
			for( const std::string& memberName : value.getMemberNames() )
			{
				bChanged |= EditJson( memberName, value[memberName] );
			}

			ImGui::TreePop();
		}

		return bChanged;
	}

	if( value.isArray() )
	{
		bool bChanged = false;
		if( ImGui::TreeNodeEx( label.c_str(), ImGuiTreeNodeFlags_DefaultOpen ) )
		{
			for( Json::ArrayIndex i = 0; i < value.size(); ++i )
			{
				bChanged |= EditJson( std::to_string( i ), value[i] );
			}

			ImGui::TreePop();
		}

		return bChanged;
	}

	switch( value.type() )
	{
	case Json::booleanValue:
	{
		bool boolValue = value.asBool();
		if( !Inspector::EditBool( label.c_str(), boolValue ) )
			return false;

		value = boolValue;
		return true;
	}
	case Json::stringValue:
	{
		std::string stringValue = value.asString();
		if( !Inspector::EditString( label.c_str(), stringValue ) )
			return false;

		value = stringValue;
		return true;
	}
	case Json::intValue:
	{
		Json::Int64 intValue = value.asInt64();
		Inspector::PropertyLabel( label.c_str() );
		if( !ImGui::DragScalar( Inspector::HiddenLabel( label.c_str() ).c_str(), ImGuiDataType_S64, &intValue ) )
			return false;

		value = intValue;
		return true;
	}
	case Json::uintValue:
	{
		Json::UInt64 uintValue = value.asUInt64();
		Inspector::PropertyLabel( label.c_str() );
		if( !ImGui::DragScalar( Inspector::HiddenLabel( label.c_str() ).c_str(), ImGuiDataType_U64, &uintValue ) )
			return false;

		value = uintValue;
		return true;
	}
	case Json::realValue:
	{
		float floatValue = value.asFloat();
		if( !Inspector::EditFloat( label.c_str(), floatValue ) )
			return false;

		value = floatValue;
		return true;
	}
	default:
		ImGui::TextDisabled( "%s: unavailable", label.c_str() );
		return false;
	}
}

bool EditResourceValue( const std::string& label, u64 resourceTypeId, Json::Value& value )
{
	std::string resourceName = value.asString();
	if( !Inspector::EditResource( label.c_str(), resourceTypeId, resourceName ) )
		return false;

	value = resourceName;
	return true;
}
} // namespace

void Inspector::PropertyLabel( const char* label )
{
	// Note: A window that sizes itself to its contents would grow every frame if a widget filled its width
	const bool  bAutoSize   = ( ImGui::GetCurrentWindow()->Flags & ImGuiWindowFlags_AlwaysAutoResize ) != 0;
	const float itemWidth   = ImGui::CalcItemWidth();
	const float startX      = ImGui::GetCursorPosX();
	const float columnWidth = bAutoSize ? ImGui::GetFontSize() * 9.0f : Clamp( ImGui::GetContentRegionAvail().x * 0.35f, ImGui::GetFontSize() * 5.0f, ImGui::GetFontSize() * 9.0f );
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted( label );
	const float labelEnd = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x + ImGui::GetScrollX() + ImGui::GetStyle().ItemSpacing.x;
	ImGui::SameLine( Max( startX + columnWidth, labelEnd ) );
	ImGui::SetNextItemWidth( bAutoSize ? itemWidth : -FLT_MIN );
}

std::string Inspector::HiddenLabel( const char* label )
{
	return std::string( "##" ) + label;
}

bool Inspector::EditResource( const char* label, u64 resourceTypeId, std::string& resourceName, const std::function<bool( std::string_view )>& isDisabledFn )
{
	const std::string currentName = resourceName;
	const char*       preview     = currentName.empty() ? kNoResourceLabel : currentName.c_str();

	bool bChanged = false;
	PropertyLabel( label );
	if( ImGui::BeginCombo( HiddenLabel( label ).c_str(), preview ) )
	{
		if( ImGui::Selectable( kNoResourceLabel, currentName.empty() ) && !currentName.empty() )
		{
			resourceName = "";
			bChanged     = true;
		}

		for( const std::string& name : App::GetSession().GetResourceManager().GetResourceNamesByTypeId( resourceTypeId ) )
		{
			const ImGuiSelectableFlags flags = isDisabledFn != nullptr && isDisabledFn( name ) ? ImGuiSelectableFlags_Disabled : ImGuiSelectableFlags_None;
			if( ImGui::Selectable( name.c_str(), name == currentName, flags ) && name != currentName )
			{
				resourceName = name;
				bChanged     = true;
			}
		}

		ImGui::EndCombo();
	}

	return bChanged;
}

std::string Inspector::GetBoneLabel( const SkeletonData& skeletonData, u32 bone )
{
	constexpr size_t kSpaces = 2;

	size_t depth = 0;
	for( u32 above = skeletonData.bones[bone].parent; above != SkeletonData::kNoParent; above = skeletonData.bones[above].parent )
	{
		++depth;
	}
	return std::string( depth * kSpaces, ' ' ) + skeletonData.bones[bone].name;
}

bool Inspector::EditFloat( const char* label, float& value, float speed )
{
	PropertyLabel( label );
	return ImGui::DragFloat( HiddenLabel( label ).c_str(), &value, speed );
}

bool Inspector::EditSlider( const char* label, float& value, float minValue, float maxValue, const char* format )
{
	PropertyLabel( label );
	return ImGui::SliderFloat( HiddenLabel( label ).c_str(), &value, minValue, maxValue, format, ImGuiSliderFlags_AlwaysClamp );
}

bool Inspector::EditVec3( const char* label, Vec3& value, float speed )
{
	PropertyLabel( label );
	return ImGui::DragFloat3( HiddenLabel( label ).c_str(), &value.x, speed );
}

bool Inspector::EditRotation( const char* label, Quat& rotation, ShownAngles& shown )
{
	if( !( rotation == shown.rotation ) )
	{
		shown = { rotation, GetEulerFromQuat( rotation ) };
	}
	if( !EditVec3( label, shown.degrees, 0.5f ) )
		return false;

	rotation       = GetQuatFromEuler( shown.degrees );
	shown.rotation = rotation;
	return true;
}

bool Inspector::EditBool( const char* label, bool& value )
{
	PropertyLabel( label );
	return ImGui::Checkbox( HiddenLabel( label ).c_str(), &value );
}

bool Inspector::EditAxes( const char* label, bool& bX, bool& bY, bool& bZ )
{
	PropertyLabel( label );
	ImGui::PushID( label );
	bool bChanged = ImGui::Checkbox( "X", &bX );
	ImGui::SameLine();
	bChanged |= ImGui::Checkbox( "Y", &bY );
	ImGui::SameLine();
	bChanged |= ImGui::Checkbox( "Z", &bZ );
	ImGui::PopID();
	return bChanged;
}

bool Inspector::EditChoice( const char* label, std::string& value, const std::vector<std::string>& choices )
{
	const std::string current = value;

	bool bChanged = false;
	PropertyLabel( label );
	if( ImGui::BeginCombo( HiddenLabel( label ).c_str(), current.empty() ? kNoResourceLabel : current.c_str() ) )
	{
		if( ImGui::Selectable( kNoResourceLabel, current.empty() ) && !current.empty() )
		{
			value    = "";
			bChanged = true;
		}

		for( const std::string& choice : choices )
		{
			if( ImGui::Selectable( choice.c_str(), choice == current ) && choice != current )
			{
				value    = choice;
				bChanged = true;
			}
		}

		ImGui::EndCombo();
	}

	return bChanged;
}

bool Inspector::EditOption( const char* label, int& index, const std::vector<const char*>& names )
{
	PropertyLabel( label );
	return ImGui::Combo( HiddenLabel( label ).c_str(), &index, names.data(), static_cast<int>( names.size() ) );
}

bool Inspector::EditFlags( const char* label, u32& flags, const std::vector<std::string>& names )
{
	u32 all   = 0;
	int count = 0;
	for( u64 i = 0; i < names.size(); ++i )
	{
		const u32 flag = 1u << i;
		all |= flag;
		count += ( flags & flag ) != 0 ? 1 : 0;
	}
	std::string preview = std::to_string( count ) + " of " + std::to_string( names.size() );
	if( ( flags & all ) == all )
	{
		preview = "All";
	}
	else if( count == 0 )
	{
		preview = "None";
	}

	PropertyLabel( label );
	if( !ImGui::BeginCombo( HiddenLabel( label ).c_str(), preview.c_str() ) )
		return false;

	bool bChanged = false;
	if( ImGui::Button( "All" ) )
	{
		flags |= all;
		bChanged = true;
	}
	ImGui::SameLine();
	if( ImGui::Button( "None" ) )
	{
		flags &= ~all;
		bChanged = true;
	}
	for( u64 i = 0; i < names.size(); ++i )
	{
		bChanged |= ImGui::CheckboxFlags( names[i].c_str(), &flags, 1u << i );
	}
	ImGui::EndCombo();
	return bChanged;
}

bool Inspector::EditCollisionFlags( CollisionFlags& flags )
{
	std::vector<std::string> names;
	for( u32 flag = 0; flag < CollisionFlags::kCount; ++flag )
	{
		names.push_back( std::to_string( flag ) );
	}

	bool bChanged = EditFlags( "Types", flags.types, names );
	if( EditFlags( "Resolve", flags.resolve, names ) )
	{
		flags.detect &= ~flags.resolve;
		bChanged = true;
	}
	if( EditFlags( "Detect", flags.detect, names ) )
	{
		flags.resolve &= ~flags.detect;
		bChanged = true;
	}
	return bChanged;
}

bool Inspector::EditString( const char* label, std::string& value )
{
	char buffer[256] = {};
	std::strncpy( buffer, value.c_str(), sizeof( buffer ) - 1 );

	PropertyLabel( label );
	if( !ImGui::InputText( HiddenLabel( label ).c_str(), buffer, sizeof( buffer ) ) )
		return false;

	value = buffer;
	return true;
}

bool Inspector::EditProperty( void* instance, const rtti::PropertyInfo& property )
{
	void* valuePtr = static_cast<u8*>( instance ) + property.Offset;

	Json::Value value;
	if( !property.Serialize( valuePtr, value ) )
	{
		ImGui::TextDisabled( "%s: unavailable", property.Name );
		return false;
	}

	const std::string label    = GetDisplayName( property.Name );
	const bool        bChanged = property.ResourceTypeId != 0 ? EditResourceValue( label, property.ResourceTypeId, value ) : EditJson( label, value );
	if( !bChanged )
		return false;

	return property.Deserialize( valuePtr, value );
}

void Inspector::ShowNote( const char* text )
{
	ImGui::TextDisabled( "%s", text );
}

bool Inspector::ShowButton( const char* label )
{
	return ImGui::Button( label );
}

void Inspector::ShowDepthTexture( u32 textureId, float maxSize )
{
	if( textureId == 0 )
		return;

	const float size = Min( ImGui::GetContentRegionAvail().x, maxSize );

	// Note: ImGui calls the callbacks while it renders, before and after this image
	ImDrawList* drawList = ImGui::GetWindowDrawList();
	drawList->AddCallback( ShowDepthAsGray, reinterpret_cast<void*>( static_cast<intptr_t>( textureId ) ) );

	// Note: OpenGL textures start at the bottom left, so V is flipped
	ImGui::Image( static_cast<ImTextureID>( textureId ), ImVec2( size, size ), ImVec2( 0.0f, 1.0f ), ImVec2( 1.0f, 0.0f ) );

	drawList->AddCallback( RestoreDepthCompare, reinterpret_cast<void*>( static_cast<intptr_t>( textureId ) ) );
}
