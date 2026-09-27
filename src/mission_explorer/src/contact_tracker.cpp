#include "mission_explorer/contact_tracker.hpp"
#include "mission_explorer/scan_snapshot.hpp"

#include <algorithm>
#include <vector>

using namespace  mission_explorer;
std::vector<ContactRef> ContactTracker::observe(const ScanSnapshot & snapshot)
{
   std::vector<ContactRef> newly_seen;
   for (const auto &cell : snapshot.cells)
   {
      if (cell.kind == underground_world::CellKind::Contact)
      {
         if (status_.find(cell.contact_id) == status_.end())
         {
            status_[cell.contact_id] = ContactStatus::Pending;
            newly_seen.push_back(ContactRef{cell.contact_id, cell.position});
         }
         
      }
      else if (cell.kind == underground_world::CellKind::ProcessedContact)
      {
         status_[cell.contact_id] = ContactStatus::Confirmed;
      }
   }
   return newly_seen;
}

bool ContactTracker::has_pending() const
{
   auto it = std::find_if(status_.begin(), status_.end(),
                        [](const auto& pair){
                        return pair.second == ContactStatus::Pending;
                     });
   return it!=status_.end();
}

ContactStatus ContactTracker::status_of(int32_t contact_id) const
{
   return status_.at(contact_id);
}
