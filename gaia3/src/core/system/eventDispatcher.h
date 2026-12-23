#pragma once

#include <core/system/type_id.h>
#include <core/system/types.h>

#include <functional>
#include <vector>

// Keeps a handler subscribed until it is destroyed or reset. Either it or the dispatcher can go first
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

// Derive from it to send events to the member functions subscribed to them. An event is any struct, and the function's
// parameter says which one it takes
class EventDispatcher
{
public:
	EventDispatcher() = default;

	EventDispatcher( const EventDispatcher& )            = delete;
	EventDispatcher& operator=( const EventDispatcher& ) = delete;

	// Note: An EventListener calls it from Subscribe, and keeps the subscription
	template <typename TListener, typename TClass, typename TEvent>
	[[nodiscard]] Subscription AddHandler( TListener* listener, void ( TClass::*handlerFn )( const TEvent& ) );

	// Note: Calls the handlers right away, in the order they subscribed. One subscribed meanwhile waits for the next event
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

	// Note: Handlers can trigger more events, and none is removed until the outermost ends
	u32 m_TriggerDepth = 0;
};

template <typename TListener, typename TClass, typename TEvent>
Subscription EventDispatcher::AddHandler( TListener* listener, void ( TClass::*handlerFn )( const TEvent& ) )
{
	return AddHandlerInternal( GetTypeId<TEvent>(), [listener, handlerFn]( const void* event ) {
		( listener->*handlerFn )( *static_cast<const TEvent*>( event ) );
	} );
}

// Derive from it to hear events. It keeps the subscriptions, which end with the object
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
