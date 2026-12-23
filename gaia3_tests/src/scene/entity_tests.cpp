#include "testHelpers.h"

#include "testComponents.h"

#include <app/scene/level.h>

namespace
{
void ExpectEqual( const ScaledTransform& actual, const ScaledTransform& expected )
{
	EXPECT_TRUE( actual.position == expected.position );
	EXPECT_TRUE( actual.rotation == expected.rotation );
	EXPECT_TRUE( actual.scale == expected.scale );
}
} // namespace

TEST( EntityTests, AddComponentSetsOwnerAndNotifiesTheComponent )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	shared<HealthComponent> component = entity->AddComponent<HealthComponent>();

	ASSERT_NE( component, nullptr );
	EXPECT_EQ( component->GetOwner(), entity );
	EXPECT_EQ( component->addCount, 1 );
}

TEST( EntityTests, AddComponentForwardsConstructorArguments )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	shared<HealthComponent> component = entity->AddComponent<HealthComponent>( 7 );

	EXPECT_EQ( component->m_Health, 7 );
}

TEST( EntityTests, AddComponentRegistersWithTheLevel )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	entity->AddComponent<HealthComponent>();

	EXPECT_EQ( level.GetComponents<HealthComponent>().size(), 1u );
}

TEST( EntityTests, GetComponentFindsByType )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	shared<HealthComponent> health = entity->AddComponent<HealthComponent>();
	shared<ArmorComponent>  armor  = entity->AddComponent<ArmorComponent>();

	const Entity* constEntity = entity;
	EXPECT_EQ( entity->GetComponent<HealthComponent>(), health.get() );
	EXPECT_EQ( constEntity->GetComponent<ArmorComponent>(), armor.get() );
}

TEST( EntityTests, GetComponentIsNullWhenMissing )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	EXPECT_EQ( entity->GetComponent<HealthComponent>(), nullptr );
}

TEST( EntityTests, RemoveComponentByTypeClearsOwnerAndNotifiesTheComponent )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	shared<HealthComponent> component = entity->AddComponent<HealthComponent>();

	EXPECT_TRUE( entity->RemoveComponent<HealthComponent>() );

	EXPECT_EQ( component->GetOwner(), nullptr );
	EXPECT_EQ( component->removeCount, 1 );
	EXPECT_EQ( entity->GetComponent<HealthComponent>(), nullptr );
	EXPECT_TRUE( level.GetComponents<HealthComponent>().empty() );
}

TEST( EntityTests, RemoveComponentByPointerRemovesOnlyThatComponent )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	shared<HealthComponent> health = entity->AddComponent<HealthComponent>();
	shared<ArmorComponent>  armor  = entity->AddComponent<ArmorComponent>();

	EXPECT_TRUE( entity->RemoveComponent( health.get() ) );

	EXPECT_EQ( entity->GetComponents().size(), 1u );
	EXPECT_EQ( entity->GetComponent<ArmorComponent>(), armor.get() );
}

TEST( EntityTests, ASecondComponentOfTheSameTypeIsRejected )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	shared<HealthComponent> first = entity->AddComponent<HealthComponent>( 1 );

	LogCapture log;
	EXPECT_EQ( entity->AddComponent<HealthComponent>( 2 ), nullptr );

	EXPECT_TRUE( log.Contains( "already has a HealthComponent" ) );
	EXPECT_EQ( entity->GetComponents().size(), 1u );
	EXPECT_EQ( entity->GetComponent<HealthComponent>(), first.get() );
	EXPECT_EQ( first->m_Health, 1 );
	EXPECT_EQ( first->addCount, 1 );
	EXPECT_EQ( level.GetComponents<HealthComponent>().size(), 1u );
}

TEST( EntityTests, ASecondComponentByNameIsRejected )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	ASSERT_NE( entity->Editor_AddComponentByName( "HealthComponent" ), nullptr );

	EXPECT_EQ( entity->Editor_AddComponentByName( "HealthComponent" ), nullptr );
	EXPECT_EQ( entity->GetComponents().size(), 1u );
}

TEST( EntityTests, AComponentTypeCanBeAddedAgainAfterRemovingIt )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	entity->AddComponent<HealthComponent>( 1 );
	ASSERT_TRUE( entity->RemoveComponent<HealthComponent>() );

	shared<HealthComponent> replacement = entity->AddComponent<HealthComponent>( 2 );

	ASSERT_NE( replacement, nullptr );
	EXPECT_EQ( entity->GetComponent<HealthComponent>(), replacement.get() );
}

TEST( EntityTests, EachEntityCanHoldItsOwnComponentOfAType )
{
	Level level;

	EXPECT_NE( level.CreateEntity( "First" )->AddComponent<HealthComponent>(), nullptr );
	EXPECT_NE( level.CreateEntity( "Second" )->AddComponent<HealthComponent>(), nullptr );
	EXPECT_EQ( level.GetComponents<HealthComponent>().size(), 2u );
}

TEST( EntityTests, HasComponentChecksTheTypeName )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	EXPECT_FALSE( entity->HasComponent( "HealthComponent" ) );

	entity->AddComponent<HealthComponent>();

	EXPECT_TRUE( entity->HasComponent( "HealthComponent" ) );
	EXPECT_FALSE( entity->HasComponent( "ArmorComponent" ) );

	entity->RemoveComponent<HealthComponent>();

	EXPECT_FALSE( entity->HasComponent( "HealthComponent" ) );
}

TEST( EntityTests, RemovingAMissingComponentFails )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	HealthComponent notAttached;

	EXPECT_FALSE( entity->RemoveComponent<HealthComponent>() );
	EXPECT_FALSE( entity->RemoveComponent( &notAttached ) );
}

TEST( EntityTests, TheGameAndTheEditorHaveTheirOwnUpdate )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	shared<HealthComponent> health = entity->AddComponent<HealthComponent>();
	shared<ArmorComponent>  armor  = entity->AddComponent<ArmorComponent>();

	entity->Update( 0.5f );
	EXPECT_EQ( health->updateCount, 1 );
	EXPECT_FLOAT_EQ( health->updatedTime, 0.5f );
	EXPECT_EQ( armor->updateCount, 0 );

	entity->Editor_Update( 0.5f );
	EXPECT_EQ( health->updateCount, 1 );
	EXPECT_EQ( armor->updateCount, 1 );
}

TEST( EntityTests, DestroyingAnEntityRemovesItsComponents )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	shared<HealthComponent> component = entity->AddComponent<HealthComponent>();

	ASSERT_TRUE( level.RemoveEntity( entity->GetId() ) );

	EXPECT_EQ( component->removeCount, 1 );
	EXPECT_EQ( component->GetOwner(), nullptr );
	EXPECT_TRUE( level.GetComponents<HealthComponent>().empty() );
}

TEST( EntityTests, SerializeComponentsWritesTypeNameAndData )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );
	entity->AddComponent<HealthComponent>( 42 );

	Json::Value json;
	ASSERT_TRUE( entity->SerializeComponents( json ) );

	ASSERT_TRUE( json.isArray() );
	ASSERT_EQ( json.size(), 1u );
	EXPECT_EQ( json[0]["m_TypeName"].asString(), "HealthComponent" );
	EXPECT_EQ( json[0]["m_Data"]["m_Health"].asInt(), 42 );
}

TEST( EntityTests, ComponentsRoundTripThroughJson )
{
	Level   sourceLevel;
	Entity* source = sourceLevel.CreateEntity( "Source" );
	source->AddComponent<HealthComponent>( 42 );
	source->AddComponent<ArmorComponent>();

	Json::Value json;
	ASSERT_TRUE( source->SerializeComponents( json ) );

	Level   targetLevel;
	Entity* target = targetLevel.CreateEntity( "Target" );
	ASSERT_TRUE( target->DeserializeComponents( json ) );

	HealthComponent* health = target->GetComponent<HealthComponent>();
	ASSERT_NE( health, nullptr );
	EXPECT_EQ( health->m_Health, 42 );
	EXPECT_EQ( health->GetOwner(), target );
	EXPECT_EQ( health->addCount, 1 );
	EXPECT_NE( target->GetComponent<ArmorComponent>(), nullptr );
	EXPECT_EQ( targetLevel.GetComponents<HealthComponent>().size(), 1u );
}

TEST( EntityTests, DeserializeComponentsReplacesExistingComponents )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	shared<HealthComponent> existing = entity->AddComponent<HealthComponent>( 1 );

	Json::Value empty( Json::arrayValue );
	ASSERT_TRUE( entity->DeserializeComponents( empty ) );

	EXPECT_TRUE( entity->GetComponents().empty() );
	EXPECT_EQ( existing->removeCount, 1 );
}

TEST( EntityTests, DeserializeComponentsRejectsNonArrays )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );

	EXPECT_FALSE( entity->DeserializeComponents( Json::Value( Json::objectValue ) ) );
}

TEST( EntityTests, DeserializeComponentsKeepsTheFirstOfADuplicatedType )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );
	entity->AddComponent<HealthComponent>( 1 );

	Json::Value first;
	ASSERT_TRUE( entity->SerializeComponents( first ) );

	Json::Value second              = first;
	second[0]["m_Data"]["m_Health"] = 2;

	Json::Value json( Json::arrayValue );
	json.append( first[0] );
	json.append( second[0] );

	LogCapture log;
	EXPECT_TRUE( entity->DeserializeComponents( json ) );

	EXPECT_TRUE( log.Contains( "ignoring a duplicate HealthComponent" ) );
	ASSERT_EQ( entity->GetComponents().size(), 1u );
	EXPECT_EQ( entity->GetComponent<HealthComponent>()->m_Health, 1 );
}

TEST( EntityTests, DeserializeComponentsReportsBadEntriesButKeepsGoodOnes )
{
	Level   level;
	Entity* entity = level.CreateEntity( "Entity" );
	entity->AddComponent<HealthComponent>( 42 );

	Json::Value good;
	ASSERT_TRUE( entity->SerializeComponents( good ) );

	Json::Value unknownType( Json::objectValue );
	unknownType["m_TypeName"] = "NoSuchComponent";
	unknownType["m_Data"]     = Json::Value( Json::objectValue );

	Json::Value json( Json::arrayValue );
	json.append( 5 );
	json.append( unknownType );
	json.append( good[0] );

	EXPECT_FALSE( entity->DeserializeComponents( json ) );

	ASSERT_EQ( entity->GetComponents().size(), 1u );
	EXPECT_EQ( entity->GetComponent<HealthComponent>()->m_Health, 42 );
}

TEST( EntityTests, EachTransformSetterSendsThePreviousAndNewTransforms )
{
	Level                        level;
	Entity*                      entity = level.CreateEntity( "Entity" );
	const shared<ArmorComponent> armor  = entity->AddComponent<ArmorComponent>();

	const Vec3 position( 1.0f, 2.0f, 3.0f );
	const Quat rotation( 0.0f, 1.0f, 0.0f, 0.0f );
	const Vec3 scale( 2.0f, 2.0f, 2.0f );

	const std::vector<ScaledTransform> expected = {
	    ScaledTransform::V_Identity,
	    ScaledTransform( position, Quat::V_Identity, Vec3::V_One ),
	    ScaledTransform( position, rotation, Vec3::V_One ),
	    ScaledTransform( position, rotation, scale ),
	    ScaledTransform::V_Identity };

	entity->SetPosition( position );
	entity->SetRotation( rotation );
	entity->SetScale( scale );
	entity->SetTransform( ScaledTransform::V_Identity );

	ASSERT_EQ( armor->moves.size(), 4u );
	for( size_t i = 0; i < armor->moves.size(); ++i )
	{
		SCOPED_TRACE( i );
		ExpectEqual( armor->moves[i].prevTransform, expected[i] );
		ExpectEqual( armor->moves[i].newTransform, expected[i + 1] );
	}
	ExpectEqual( entity->GetTransform(), ScaledTransform::V_Identity );
}

TEST( EntityTests, OnlyComponentsOfTheMovedEntityHearIt )
{
	Level                        level;
	Entity*                      entity  = level.CreateEntity( "Entity" );
	Entity*                      other   = level.CreateEntity( "Other" );
	const shared<ArmorComponent> armor   = entity->AddComponent<ArmorComponent>();
	const shared<ArmorComponent> another = other->AddComponent<ArmorComponent>();

	entity->SetPosition( Vec3::V_One );

	EXPECT_EQ( armor->moves.size(), 1u );
	EXPECT_TRUE( another->moves.empty() );
}

TEST( EntityTests, ARemovedComponentStopsHearingTransformChanged )
{
	Level                        level;
	Entity*                      entity = level.CreateEntity( "Entity" );
	const shared<ArmorComponent> armor  = entity->AddComponent<ArmorComponent>();
	ASSERT_TRUE( entity->RemoveComponent<ArmorComponent>() );

	entity->SetPosition( Vec3::V_One );

	EXPECT_TRUE( armor->moves.empty() );
}
