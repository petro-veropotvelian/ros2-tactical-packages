// include/mission_explorer/contact_tracker.hpp
#pragma once
#include <map>
#include <vector>
#include "mission_explorer/scan_snapshot.hpp"

namespace mission_explorer
{

enum class ContactStatus { Pending, Confirmed };

// A separate class, not a field in DfsPlanner — this way the behavior "when to trigger,
// when to consider confirmed" can be tested separately from the traversal logic.
class ContactTracker
{
public:
  // Call on every new ScanSnapshot. Returns a ContactRef for newly seen contacts
  // that are not yet in the tracker (i.e., candidates for triggering).
  std::vector<ContactRef> observe(const ScanSnapshot & snapshot);

  bool has_pending() const;                 //  -> ENGAGING status in  /student/status
  ContactStatus status_of(int32_t contact_id) const;

private:
  std::map<int32_t, ContactStatus> status_;
};

}  // namespace mission_explorer