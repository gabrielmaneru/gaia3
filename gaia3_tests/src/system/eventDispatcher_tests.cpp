#include "testHelpers.h"

#include <app/scene/componentFactory.h>
#include <app/scene/level.h>
#include <core/system/eventDispatcher.h>

#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace
{
struct Damaged
{
	int amount = 0;
};

struct Healed
{
	int amount = 0;
};

class Listener
{
public:
	Listener( std::string name, std::vector<std::string>& calls )
	    : m_Name( std::move( name ) ), m_Calls( calls )
	{
	}

	void OnDamaged( const Damaged& event )
	{
		m_Calls.push_back( m_Name + " damaged " + std::to_string( event.amount ) );
		if( onDamagedFn )
		{
			onDamagedFn();
		}
	}

	void OnDamagedToo( const Damaged& event ) { m_Calls.push_back( m_Name + " damaged too" ); }
	void OnHealed( const Healed& event ) { m_Calls.push_back( m_Name + " healed " + std::to_string( event.amount ) ); }

	// Note: What the handler does when it is called, besides adding the call
	std::function<void()> onDamagedFn;

private:
	std::string               m_Name;
	std::vector<std::string>& m_Calls;
};

class EventDispatcherTests : public testing::Test
{
protected:
	using Calls = std::vector<std::string>;

	// Note: Gives the calls since the last time, and clears the list
	Calls TakeCalls() { return std::exchange( m_Calls, {} ); }

	Calls           m_Calls;
	EventDispatcher m_Dispatcher;
	Listener        m_A{ "A", m_Calls };
	Listener        m_B{ "B", m_Calls };
};

class Enemy : public EventListener
{
public:
	Enemy( EventDispatcher* dispatcher, int& damage )
	    : m_Damage( damage )
	{
		Subscribe( dispatcher, &Enemy::OnDamaged );
	}

	void OnDamaged( const Damaged& event ) { m_Damage += event.amount; }

private:
	int& m_Damage;
};

class ListeningComponent : public Component
{
	RTTI_DECLARE_COMP( ListeningComponent, Component )
public:
	void Listen( EventDispatcher* dispatcher ) { Subscribe( dispatcher, &ListeningComponent::OnDamaged ); }
	void OnDamaged( const Damaged& event ) { m_Damage += event.amount; }

	int m_Damage = 0;
};
} // namespace

RTTI_DEFINE_COMP( ListeningComponent,
                  RTTI_PROPERTY( m_Damage ) )

TEST_F( EventDispatcherTests, AnEventWithoutHandlersDoesNothing )
{
	m_Dispatcher.Trigger( Damaged{ 1 } );

	EXPECT_EQ( TakeCalls(), Calls{} );
}

TEST_F( EventDispatcherTests, OnlyHandlersOfTheEventAreCalledInOrder )
{
	const Subscription b      = m_Dispatcher.AddHandler( &m_B, &Listener::OnDamaged );
	const Subscription healed = m_Dispatcher.AddHandler( &m_A, &Listener::OnHealed );
	const Subscription a      = m_Dispatcher.AddHandler( &m_A, &Listener::OnDamaged );

	m_Dispatcher.Trigger( Damaged{ 5 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "B damaged 5", "A damaged 5" } ) );

	m_Dispatcher.Trigger( Healed{ 2 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "A healed 2" } ) );
}

TEST_F( EventDispatcherTests, AnObjectCanHaveSeveralHandlersForAnEvent )
{
	const Subscription first  = m_Dispatcher.AddHandler( &m_A, &Listener::OnDamaged );
	const Subscription second = m_Dispatcher.AddHandler( &m_A, &Listener::OnDamagedToo );

	m_Dispatcher.Trigger( Damaged{ 1 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "A damaged 1", "A damaged too" } ) );
}

TEST_F( EventDispatcherTests, ADestroyedOrResetSubscriptionStopsHearing )
{
	Subscription a = m_Dispatcher.AddHandler( &m_A, &Listener::OnDamaged );
	{
		const Subscription b = m_Dispatcher.AddHandler( &m_B, &Listener::OnDamaged );
	}
	m_Dispatcher.Trigger( Damaged{ 1 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "A damaged 1" } ) );

	EXPECT_TRUE( a.IsActive() );
	a.Reset();
	EXPECT_FALSE( a.IsActive() );
	m_Dispatcher.Trigger( Damaged{ 1 } );
	EXPECT_EQ( TakeCalls(), Calls{} );
}

TEST_F( EventDispatcherTests, AMovedSubscriptionKeepsHearing )
{
	Subscription first = m_Dispatcher.AddHandler( &m_A, &Listener::OnDamaged );
	Subscription moved = std::move( first );
	EXPECT_FALSE( first.IsActive() );
	m_Dispatcher.Trigger( Damaged{ 1 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "A damaged 1" } ) );

	// Note: Assigning a new subscription ends the old one
	moved = m_Dispatcher.AddHandler( &m_B, &Listener::OnDamaged );
	m_Dispatcher.Trigger( Damaged{ 2 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "B damaged 2" } ) );
}

TEST_F( EventDispatcherTests, AHandlerCanUnsubscribeItselfAndTheNextOne )
{
	Subscription       a = m_Dispatcher.AddHandler( &m_A, &Listener::OnDamaged );
	Subscription       b = m_Dispatcher.AddHandler( &m_B, &Listener::OnDamaged );
	const Subscription c = m_Dispatcher.AddHandler( &m_B, &Listener::OnDamagedToo );
	m_A.onDamagedFn      = [&]() {
		a.Reset();
		b.Reset();
	};

	m_Dispatcher.Trigger( Damaged{ 1 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "A damaged 1", "B damaged too" } ) );
	m_Dispatcher.Trigger( Damaged{ 2 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "B damaged too" } ) );
}

TEST_F( EventDispatcherTests, AHandlerSubscribedMeanwhileWaitsForTheNextEvent )
{
	const Subscription        a = m_Dispatcher.AddHandler( &m_A, &Listener::OnDamaged );
	std::vector<Subscription> added;
	m_A.onDamagedFn = [&]() {
		// Note: Adds enough handlers to move the list in memory while an event is being sent
		while( added.size() < 100 )
		{
			added.push_back( m_Dispatcher.AddHandler( &m_B, &Listener::OnDamagedToo ) );
		}
	};

	m_Dispatcher.Trigger( Damaged{ 1 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "A damaged 1" } ) );
	m_Dispatcher.Trigger( Damaged{ 1 } );
	EXPECT_EQ( TakeCalls().size(), 101u );
}

TEST_F( EventDispatcherTests, AHandlerCanTriggerMoreEvents )
{
	Subscription       a      = m_Dispatcher.AddHandler( &m_A, &Listener::OnDamaged );
	const Subscription b      = m_Dispatcher.AddHandler( &m_B, &Listener::OnDamagedToo );
	const Subscription healed = m_Dispatcher.AddHandler( &m_B, &Listener::OnHealed );
	m_A.onDamagedFn           = [&]() {
		a.Reset();
		m_Dispatcher.Trigger( Healed{ 3 } );
	};

	// Note: The inner event ends before the outer one continues, and the handler that was removed is still in the list
	m_Dispatcher.Trigger( Damaged{ 1 } );
	EXPECT_EQ( TakeCalls(), ( Calls{ "A damaged 1", "B healed 3", "B damaged too" } ) );
}

TEST_F( EventDispatcherTests, TheDispatcherCanGoFirst )
{
	Subscription subscription;
	{
		EventDispatcher dispatcher;
		subscription = dispatcher.AddHandler( &m_A, &Listener::OnDamaged );
	}
	subscription.Reset();
	EXPECT_FALSE( subscription.IsActive() );
}

TEST_F( EventDispatcherTests, ADestroyedEventListenerStopsHearing )
{
	int damage = 0;
	{
		const Enemy enemy( &m_Dispatcher, damage );
		m_Dispatcher.Trigger( Damaged{ 2 } );
	}
	m_Dispatcher.Trigger( Damaged{ 2 } );

	EXPECT_EQ( damage, 2 );
}

TEST_F( EventDispatcherTests, ARemovedComponentStopsHearing )
{
	Level                            level;
	Entity*                          entity  = level.CreateEntity( "Entity" );
	const shared<ListeningComponent> removed = entity->AddComponent<ListeningComponent>();
	const shared<ListeningComponent> cleared = level.CreateEntity( "Other" )->AddComponent<ListeningComponent>();
	removed->Listen( &m_Dispatcher );
	cleared->Listen( &m_Dispatcher );
	m_Dispatcher.Trigger( Damaged{ 1 } );

	ASSERT_TRUE( entity->RemoveComponent<ListeningComponent>() );
	m_Dispatcher.Trigger( Damaged{ 1 } );
	level.ClearEntities();
	m_Dispatcher.Trigger( Damaged{ 1 } );

	EXPECT_EQ( removed->m_Damage, 1 );
	EXPECT_EQ( cleared->m_Damage, 2 );
}
