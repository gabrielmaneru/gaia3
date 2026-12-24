#include "eventDispatcher.h"

#include <utility>

Subscription::Subscription( Subscription&& other ) noexcept
    : m_Handler( std::move( other.m_Handler ) )
{
}

Subscription& Subscription::operator=( Subscription&& other ) noexcept
{
	if( this != &other )
	{
		Reset();
		m_Handler = std::move( other.m_Handler );
	}
	return *this;
}

void Subscription::Reset()
{
	// Note: Only marked as removed, as this handler may be running. The dispatcher deletes it later
	if( m_Handler != nullptr )
	{
		m_Handler->bSubscribed = false;
		m_Handler.reset();
	}
}

Subscription EventDispatcher::AddHandlerInternal( u64 eventTypeId, std::function<void( const void* )> callFn )
{
	RemoveUnsubscribed();

	const shared<Subscription::Handler> handler = new_shared<Subscription::Handler>();
	handler->eventTypeId                        = eventTypeId;
	handler->callFn                             = std::move( callFn );
	m_Handlers.push_back( handler );
	return Subscription( handler );
}

void EventDispatcher::TriggerInternal( u64 eventTypeId, const void* event )
{
	++m_TriggerDepth;

	// Note: Uses indices, as a handler can add others and move the list
	const size_t handlerCount = m_Handlers.size();
	for( size_t i = 0; i < handlerCount; ++i )
	{
		const Subscription::Handler& handler = *m_Handlers[i];
		if( handler.bSubscribed && handler.eventTypeId == eventTypeId )
		{
			handler.callFn( event );
		}
	}

	--m_TriggerDepth;
	RemoveUnsubscribed();
}

void EventDispatcher::RemoveUnsubscribed()
{
	if( m_TriggerDepth == 0 )
	{
		std::erase_if( m_Handlers, []( const shared<Subscription::Handler>& handler ) { return !handler->bSubscribed; } );
	}
}
