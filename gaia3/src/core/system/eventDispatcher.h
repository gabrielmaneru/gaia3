#pragma once

#include <core/system/type_id.h>
#include <core/system/types.h>

#include <functional>
#include <vector>

// Keeps a handler subscribed until it is destroyed or reset. It doesn't matter whether it or the dispatcher is destroyed first
class Subscription
{
public:
	Subscription() = default;
	~Subscription() { Reset(); }

	Subscription( Subscription&& other ) noexcept;
	Subscription& operator=( Subscription&& other ) noexcept;

	void Reset();
	bool IsActive() const { return m_Handler != nullptr; }

private:
	friend class EventDispatcher;

	struct Handler
	{
		u64                                eventTypeId = 0;
		std::function<void( const void* )> callFn;
		bool                               bSubscribed = true;
	};

	explicit Subscription( const shared<Handler>& handler )
	    : m_Handler( handler )
	{
	}

	shared<Handler> m_Handler;
};

// The base of what sends events to the functions that subscribe to them. An event is any struct, and a function gets the events of the type
// of its parameter
class EventDispatcher
{
public:
	EventDispatcher() = default;

	EventDispatcher( const EventDispatcher& )            = delete;
	EventDispatcher& operator=( const EventDispatcher& ) = delete;

	// Note: EventListener::Subscribe calls it and keeps the subscription
	template <typename TListener, typename TClass, typename TEvent>
	[[nodiscard]] Subscription AddHandler( TListener* listener, void ( TClass::*handlerFn )( const TEvent& ) );

	// Note: Calls the handlers now, in the order they subscribed. The ones added by a handler only get the next event
	template <typename TEvent>
	void Trigger( const TEvent& event )
	{
		TriggerInternal( GetTypeId<TEvent>(), &event );
	}

private:
	Subscription AddHandlerInternal( u64 eventTypeId, std::function<void( const void* )> callFn );
	void         TriggerInternal( u64 eventTypeId, const void* event );
	void         RemoveUnsubscribed();

	std::vector<shared<Subscription::Handler>> m_Handlers;

	// Note: Handlers can trigger other events. Removed ones are deleted once the first event ends
	u32 m_TriggerDepth = 0;
};

template <typename TListener, typename TClass, typename TEvent>
Subscription EventDispatcher::AddHandler( TListener* listener, void ( TClass::*handlerFn )( const TEvent& ) )
{
	return AddHandlerInternal( GetTypeId<TEvent>(), [listener, handlerFn]( const void* event ) {
		( listener->*handlerFn )( *static_cast<const TEvent*>( event ) );
	} );
}

// The base of what listens to events. Its subscriptions end when it is destroyed
class EventListener
{
public:
	EventListener( const EventListener& )            = delete;
	EventListener& operator=( const EventListener& ) = delete;

protected:
	EventListener()  = default;
	~EventListener() = default;

	template <typename TClass, typename TEvent>
	void Subscribe( EventDispatcher* dispatcher, void ( TClass::*handlerFn )( const TEvent& ) )
	{
		m_Subscriptions.push_back( dispatcher->AddHandler( static_cast<TClass*>( this ), handlerFn ) );
	}

	void UnsubscribeAll() { m_Subscriptions.clear(); }

private:
	std::vector<Subscription> m_Subscriptions;
};
