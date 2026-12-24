#include "rtti.h"

#include <core/system/log.h>

const rtti::PropertyInfo* rtti::TypeInfo::FindProperty( std::string_view propertyName ) const
{
	for( size_t i = 0; i < PropertyCount; ++i )
	{
		if( Properties[i].Name == propertyName )
			return &Properties[i];
	}

	return nullptr;
}

bool rtti::TypeInfo::IsA( const TypeInfo& other ) const
{
	for( const TypeInfo* type = this; type != nullptr; type = type->Base )
	{
		if( type == &other )
			return true;
	}
	return false;
}

std::vector<rtti::PropertyInfo> rtti::AddBaseProperties( const TypeInfo& baseInfo, u64 baseTypeId, size_t baseOffset, const std::vector<PropertyInfo>& properties )
{
	GAIA_ASSERT( baseInfo.TypeId == baseTypeId );

	std::vector<PropertyInfo> all;
	for( size_t i = 0; i < baseInfo.PropertyCount; ++i )
	{
		all.push_back( baseInfo.Properties[i] );
		all.back().Offset += baseOffset;
	}
	for( const PropertyInfo& property : properties )
	{
		// Note: Properties are saved by name, so one would overwrite the other
		GAIA_ASSERT( baseInfo.FindProperty( property.Name ) == nullptr );
		all.push_back( property );
	}
	return all;
}

rtti::Registry& rtti::Registry::Instance()
{
	static Registry instance;
	return instance;
}

void rtti::Registry::Register( const TypeInfo& typeInfo )
{
	for( const TypeInfo* existingType : m_Types )
	{
		if( existingType->TypeId == typeInfo.TypeId )
			return;
	}

	m_Types.push_back( &typeInfo );
}

const rtti::TypeInfo* rtti::Registry::FindByName( std::string_view typeName ) const
{
	for( const TypeInfo* typeInfo : m_Types )
	{
		if( typeInfo->Name == typeName )
			return typeInfo;
	}

	return nullptr;
}

const rtti::TypeInfo* rtti::Registry::FindById( u64 typeId ) const
{
	for( const TypeInfo* typeInfo : m_Types )
	{
		if( typeInfo->TypeId == typeId )
			return typeInfo;
	}

	return nullptr;
}

bool rtti::SerializeObject( const void* instance, const TypeInfo& typeInfo, Json::Value& outObject )
{
	if( instance == nullptr )
		return false;

	outObject = Json::Value( Json::objectValue );

	const u8* rawInstance = reinterpret_cast<const u8*>( instance );
	for( size_t i = 0; i < typeInfo.PropertyCount; ++i )
	{
		const PropertyInfo& property      = typeInfo.Properties[i];
		const void*         propertyValue = rawInstance + property.Offset;

		Json::Value serializedValue;
		if( !property.Serialize( propertyValue, serializedValue ) )
		{
			GAIA_ERROR( "RTTI: failed to serialize {}::{}", typeInfo.Name, property.Name );
			return false;
		}

		outObject[property.Name] = std::move( serializedValue );
	}

	return true;
}

bool rtti::DeserializeObject( void* instance, const TypeInfo& typeInfo, const Json::Value& sourceObject )
{
	if( instance == nullptr || !sourceObject.isObject() )
		return false;

	u8* rawInstance = reinterpret_cast<u8*>( instance );
	for( const std::string& propertyName : sourceObject.getMemberNames() )
	{
		const PropertyInfo* property = typeInfo.FindProperty( propertyName );
		if( property == nullptr )
			continue;

		const Json::Value& serializedValue = sourceObject[propertyName];
		void*              propertyValue   = rawInstance + property->Offset;
		if( !property->Deserialize( propertyValue, serializedValue ) )
		{
			GAIA_ERROR( "RTTI: invalid value for {}::{}", typeInfo.Name, property->Name );
			return false;
		}
	}

	return true;
}
