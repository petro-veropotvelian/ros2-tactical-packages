#include "payload_action/target_verificator.hpp"


namespace payload_action
{

bool TargetVerificator::try_accept(int32_t contact_id)
{
   if (processed_.contains(contact_id))
   {
      return false;
   }
   processed_.insert(contact_id);
   return true;
}

}