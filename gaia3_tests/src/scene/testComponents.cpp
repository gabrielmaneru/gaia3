#include "testComponents.h"

RTTI_DEFINE_COMP( HealthComponent,
                  RTTI_PROPERTY( m_Health ) )

RTTI_DEFINE_COMP( ArmorComponent,
                  RTTI_PROPERTY( m_Armor ) )

RTTI_DEFINE_TYPE( ItemComponent,
                  RTTI_PROPERTY( m_Weight ) )

RTTI_DEFINE_COMP( PotionComponent,
                  RTTI_PROPERTY( m_Amount ) )

RTTI_DEFINE_COMP( StrongPotionComponent,
                  RTTI_PROPERTY( m_Strength ) )

RTTI_DEFINE_COMP( PoisonComponent )
