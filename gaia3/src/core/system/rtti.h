#pragma once

#include <core/system/serializationTypes.h>
#include <core/system/type_id.h>
#include <json/json.h>
#include <core/system/types.h>

#include <cstddef>
#include <limits>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace rtti
{

struct PropertyInfo
{
	using SerializeFunc   = bool ( * )( const void* valuePtr, Json::Value& outValue );
	using DeserializeFunc = bool ( * )( void* valuePtr, const Json::Value& inValue );

	const char*     Name;
	u64             TypeId;
	size_t          Offset;
	SerializeFunc   Serialize;
	DeserializeFunc Deserialize;

	// Note: 0 when the property isn't a resource
	u64 ResourceTypeId;
};

struct TypeInfo
{
	const char*         Name;
	u64                 TypeId;
	const PropertyInfo* Properties;
	size_t              PropertyCount;

	// Note: Null when it has no base
	const TypeInfo* Base;

	const PropertyInfo* FindProperty( std::string_view propertyName ) const;

	// Note: Whether it is that type or derives from it
	bool IsA( const TypeInfo& other ) const;
};

class Registry
{
public:
	static Registry& Instance();

	void            Register( const TypeInfo& typeInfo );
	const TypeInfo* FindByName( std::string_view typeName ) const;
	const TypeInfo* FindById( u64 typeId ) const;

private:
	std::vector<const TypeInfo*> m_Types;
};

template <typename T, typename = void>
struct HasStaticTypeInfo : std::false_type
{
};

template <typename T>
struct HasStaticTypeInfo<T, std::void_t<decltype( T::StaticTypeInfo() )>> : std::true_type
{
};

template <typename T>
struct IsVectorOfUnique : std::false_type
{
};

template <typename T>
struct IsVectorOfUnique<std::vector<unique<T>>> : std::true_type
{
	using ElementType = T;
};

template <typename T>
concept IsResourceRef = requires( T& value, const T& constValue ) {
	typename T::ResourceType;
	constValue.GetName();
	value.SetName( std::string_view{} );
};

template <typename T>
bool ValueToJson( const T& value, Json::Value& outValue )
{
	if constexpr( IsResourceRef<T> )
	{
		outValue = Json::Value( value.GetName() );
		return true;
	}
	else if constexpr( std::is_same_v<T, bool> )
	{
		outValue = value;
		return true;
	}
	else if constexpr( std::is_same_v<T, std::string> )
	{
		outValue = Json::Value( value );
		return true;
	}
	else if constexpr( std::is_same_v<T, Json::Value> )
	{
		outValue = value;
		return true;
	}
	else if constexpr( std::is_same_v<T, const char*> )
	{
		if( value == nullptr )
		{
			outValue = Json::Value( "" );
			return true;
		}

		outValue = Json::Value( value );
		return true;
	}
	else if constexpr( std::is_enum_v<T> )
	{
		using UnderlyingType = std::underlying_type_t<T>;
		return ValueToJson( static_cast<UnderlyingType>( value ), outValue );
	}
	else if constexpr( std::is_integral_v<T> && std::is_unsigned_v<T> )
	{
		outValue = static_cast<Json::UInt64>( value );
		return true;
	}
	else if constexpr( std::is_integral_v<T> )
	{
		outValue = static_cast<Json::Int64>( value );
		return true;
	}
	else if constexpr( std::is_floating_point_v<T> )
	{
		outValue = static_cast<double>( value );
		return true;
	}
	else if constexpr( HasStaticTypeInfo<T>::value )
	{
		return SerializeObject( &value, T::StaticTypeInfo(), outValue );
	}
	else if constexpr( IsVectorOfUnique<T>::value )
	{
		using ElementType = typename IsVectorOfUnique<T>::ElementType;

		outValue = Json::Value( Json::arrayValue );
		for( const unique<ElementType>& element : value )
		{
			if( element == nullptr )
				continue;

			Json::Value elementJson;
			if( !SerializeObject( element.get(), ElementType::StaticTypeInfo(), elementJson ) )
				return false;

			outValue.append( std::move( elementJson ) );
		}

		return true;
	}

	return false;
}

template <typename T>
bool ValueFromJson( const Json::Value& inValue, T& outValue )
{
	if constexpr( IsResourceRef<T> )
	{
		if( !inValue.isString() )
			return false;

		outValue.SetName( inValue.asString() );
		return true;
	}
	else if constexpr( std::is_same_v<T, bool> )
	{
		if( !inValue.isBool() )
			return false;

		outValue = inValue.asBool();
		return true;
	}
	else if constexpr( std::is_same_v<T, std::string> )
	{
		if( !inValue.isString() )
			return false;

		outValue = inValue.asString();
		return true;
	}
	else if constexpr( std::is_same_v<T, Json::Value> )
	{
		outValue = inValue;
		return true;
	}
	else if constexpr( std::is_integral_v<T> && std::is_unsigned_v<T> )
	{
		if( !inValue.isUInt64() )
			return false;

		const Json::UInt64 parsedValue = inValue.asUInt64();
		if( parsedValue > std::numeric_limits<T>::max() )
			return false;

		outValue = static_cast<T>( parsedValue );
		return true;
	}
	else if constexpr( std::is_integral_v<T> )
	{
		if( !inValue.isInt64() )
			return false;

		const Json::Int64 parsedValue = inValue.asInt64();
		if( parsedValue < std::numeric_limits<T>::min() || parsedValue > std::numeric_limits<T>::max() )
			return false;

		outValue = static_cast<T>( parsedValue );
		return true;
	}
	else if constexpr( std::is_floating_point_v<T> )
	{
		if( !inValue.isNumeric() )
			return false;

		outValue = static_cast<T>( inValue.asDouble() );
		return true;
	}
	else if constexpr( std::is_enum_v<T> )
	{
		using UnderlyingType = std::underlying_type_t<T>;
		UnderlyingType parsedValue{};
		if( !ValueFromJson( inValue, parsedValue ) )
			return false;

		outValue = static_cast<T>( parsedValue );
		return true;
	}
	else if constexpr( HasStaticTypeInfo<T>::value )
	{
		if( !inValue.isObject() )
			return false;

		return DeserializeObject( &outValue, T::StaticTypeInfo(), inValue );
	}
	else if constexpr( IsVectorOfUnique<T>::value )
	{
		using ElementType = typename IsVectorOfUnique<T>::ElementType;

		if( !inValue.isArray() )
			return false;

		outValue.clear();
		for( const Json::Value& elementJson : inValue )
		{
			unique<ElementType> element = new_unique<ElementType>();
			if( !DeserializeObject( element.get(), ElementType::StaticTypeInfo(), elementJson ) )
				return false;

			outValue.push_back( std::move( element ) );
		}

		return true;
	}

	return false;
}

template <typename T>
PropertyInfo MakeProperty( const char* propertyName, size_t propertyOffset )
{
	u64 resourceTypeId = 0;
	if constexpr( IsResourceRef<T> )
	{
		resourceTypeId = GetTypeId<typename T::ResourceType>();
	}

	return PropertyInfo{ propertyName,
	                     GetTypeId<T>(),
	                     propertyOffset,
	                     []( const void* valuePtr, Json::Value& outValue ) {
		                     return ValueToJson( *reinterpret_cast<const T*>( valuePtr ), outValue );
	                     },
	                     []( void* valuePtr, const Json::Value& inValue ) {
		                     return ValueFromJson( inValue, *reinterpret_cast<T*>( valuePtr ) );
	                     },
	                     resourceTypeId };
}

// Note: The properties of the base go first, with their offsets in the derived type. If the base derives from a registered type, it has to be
// registered too
std::vector<PropertyInfo> AddBaseProperties( const TypeInfo& baseInfo, u64 baseTypeId, size_t baseOffset, const std::vector<PropertyInfo>& properties );

template <typename T>
std::vector<PropertyInfo> WithBaseProperties( const std::vector<PropertyInfo>& properties )
{
	using Base = typename T::Super;
	if constexpr( HasStaticTypeInfo<Base>::value )
	{
		// Note: Any address works, as nothing is read from it
		constexpr size_t kAddress   = 4096;
		const Base*      base       = static_cast<const Base*>( reinterpret_cast<const T*>( kAddress ) );
		const size_t     baseOffset = reinterpret_cast<size_t>( base ) - kAddress;
		return AddBaseProperties( Base::StaticTypeInfo(), GetTypeId<Base>(), baseOffset, properties );
	}
	else
	{
		return properties;
	}
}

template <typename T>
TypeInfo CreateTypeInfo( const char* typeName, const PropertyInfo* properties, size_t propertyCount )
{
	const TypeInfo* base = nullptr;
	if constexpr( HasStaticTypeInfo<typename T::Super>::value )
	{
		base = &T::Super::StaticTypeInfo();
	}
	return TypeInfo{ typeName, GetTypeId<T>(), properties, propertyCount, base };
}

bool SerializeObject( const void* instance, const TypeInfo& typeInfo, Json::Value& outObject );
bool DeserializeObject( void* instance, const TypeInfo& typeInfo, const Json::Value& sourceObject );

template <typename T>
bool Serialize( const T& instance, Json::Value& outObject )
{
	return SerializeObject( &instance, T::StaticTypeInfo(), outObject );
}

template <typename T>
bool Deserialize( T& instance, const Json::Value& sourceObject )
{
	return DeserializeObject( &instance, T::StaticTypeInfo(), sourceObject );
}
} // namespace rtti

// Note: Super is the base class, whose properties it also has. It is void when there is none
#define RTTI_DECLARE_DERIVED( TypeName, BaseType )   \
public:                                              \
	using DeclaredType = TypeName;                   \
	using Super        = BaseType;                   \
	static const ::rtti::TypeInfo& StaticTypeInfo(); \
                                                     \
private:

#define RTTI_DECLARE_TYPE( TypeName ) RTTI_DECLARE_DERIVED( TypeName, void )

// Note: The list of properties can be empty
#define RTTI_DEFINE_TYPE( TypeName, ... )                                                                                     \
	const ::rtti::TypeInfo& TypeName::StaticTypeInfo()                                                                        \
	{                                                                                                                         \
		using ThisType                                             = TypeName;                                                \
		static const std::vector<::rtti::PropertyInfo> kProperties = ::rtti::WithBaseProperties<TypeName>( { __VA_ARGS__ } ); \
		static const ::rtti::TypeInfo                  kTypeInfo   = ::rtti::CreateTypeInfo<TypeName>(                        \
		    #TypeName, kProperties.data(), kProperties.size() );                                                              \
		static const bool kRegistered = []() {                                                                                \
			::rtti::Registry::Instance().Register( kTypeInfo );                                                               \
			return true;                                                                                                      \
		}();                                                                                                                  \
		(void)kRegistered;                                                                                                    \
		return kTypeInfo;                                                                                                     \
	}

#define RTTI_PROPERTY( MemberName ) ::rtti::MakeProperty<decltype( ThisType::MemberName )>( #MemberName, offsetof( ThisType, MemberName ) )
