// include/payloa_action/target_verificator.hpp
#pragma once

#include <cstdlib>
#include <set>

namespace payload_action
{

class TargetVerificator
{
public:
   bool try_accept(int32_t contact_id);
private:
   std::set<int32_t> processed_;
};

}