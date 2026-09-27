// test/contact_tracker_test.cpp
#include <gtest/gtest.h>
#include <vector>
#include "mission_explorer/contact_tracker.hpp"
#include "mission_explorer/scan_snapshot.hpp"

namespace
{
   const mission_explorer::ScanSnapshot snap0
   {
      {1,1},
      {
         {{0, 0},
               underground_world::CellKind::Free, 0 },
         {{1, 0},
               underground_world::CellKind::Wall, 0 },
         {{2, 0},
               underground_world::CellKind::Free, 0 },
         {{0, 1},
               underground_world::CellKind::Start, 0 },
         {{1, 1},
               underground_world::CellKind::Free, 0 },
         {{2, 1},
               underground_world::CellKind::Contact, 44 },
         {{0, 2},
               underground_world::CellKind::Wall, 0 },
         { {1, 2},
               underground_world::CellKind::Wall, 0 },
         {{2, 2},
               underground_world::CellKind::Free, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap1
   {
      {1,1},
      {
         {{0, 0},
               underground_world::CellKind::Free, 0 },
         {{1, 0},
               underground_world::CellKind::Wall, 0 },
         {{2, 0},
               underground_world::CellKind::Free, 0 },
         {{0, 1},
               underground_world::CellKind::Start, 0 },
         {{1, 1},
               underground_world::CellKind::Free, 0 },
         {{2, 1},
               underground_world::CellKind::ProcessedContact, 44 },
         {{0, 2},
               underground_world::CellKind::Wall, 0 },
         { {1, 2},
               underground_world::CellKind::Wall, 0 },
         {{2, 2},
               underground_world::CellKind::Free, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap2
   {
      {2,1},
      {
         {{1, 0},
               underground_world::CellKind::Wall, 0 },
         {{2, 0},
               underground_world::CellKind::Free, 0 },
         {{3, 0},
               underground_world::CellKind::Contact, 55 },
         {{1, 1},
               underground_world::CellKind::Free, 0 },
         {{2, 1},
               underground_world::CellKind::ProcessedContact, 44 },
         {{3, 1},
               underground_world::CellKind::Wall, 0 },
         {{1, 2},
               underground_world::CellKind::Wall, 0 },
         {{2, 2},
               underground_world::CellKind::Free, 0 },
         {{3, 2},
               underground_world::CellKind::Free, 0 }
      }
   };

   const mission_explorer::ScanSnapshot snap3
   {
      {2,2},
      {
         {{1, 1},
               underground_world::CellKind::Free, 0 },
         {{2, 1},
               underground_world::CellKind::ProcessedContact, 44 },
         {{3, 1},
               underground_world::CellKind::Wall, 0 },
         {{1, 2},
               underground_world::CellKind::Wall, 0 },
         {{2, 2},
               underground_world::CellKind::Free, 0 },
         {{3, 2},
               underground_world::CellKind::Free, 0 },
         {{1, 3},
               underground_world::CellKind::Contact, 77 },
         {{2, 3},
               underground_world::CellKind::Free, 0 },
         {{3, 3},
               underground_world::CellKind::Contact, 88 }
      }
   };
   TEST(ContactTrackerTest, UnknownBeforeAnyUpdate)
   {
      mission_explorer::ContactTracker tracker;
      EXPECT_FALSE(tracker.has_pending());
   }

   TEST(ContactTrackerTest, ObserveAndDetectContact)
   {
      mission_explorer::ContactTracker tracker;
      std::vector<mission_explorer::ContactRef> v_contacts = tracker.observe(snap0);
      EXPECT_TRUE(tracker.has_pending());
      EXPECT_EQ(1, v_contacts.size());
      EXPECT_EQ(44, v_contacts[0].contact_id);
      EXPECT_EQ(mission_explorer::ContactStatus::Pending, tracker.status_of(44));
   }

   TEST(ContactTrackerTest, ExistingContactProcessedAndNewContactDetected)
   {
      mission_explorer::ContactTracker tracker;
      std::vector<mission_explorer::ContactRef> v_contacts1 = tracker.observe(snap0);
      EXPECT_TRUE(tracker.has_pending());
      EXPECT_EQ(1, v_contacts1.size());
      EXPECT_EQ(44, v_contacts1[0].contact_id);
      EXPECT_EQ(mission_explorer::ContactStatus::Pending, tracker.status_of(44));
      std::vector<mission_explorer::ContactRef> v_contacts2 = tracker.observe(snap1);
      EXPECT_FALSE(tracker.has_pending());
      EXPECT_TRUE(v_contacts2.empty());
      std::vector<mission_explorer::ContactRef> v_contacts3 = tracker.observe(snap2);
      EXPECT_EQ(55, v_contacts3[0].contact_id);
      EXPECT_EQ(mission_explorer::ContactStatus::Confirmed, tracker.status_of(44));
      EXPECT_EQ(mission_explorer::ContactStatus::Pending, tracker.status_of(55));
   }

   TEST(ContactTrackerTest, SameActiveContactNotReTriggered)
   {
      mission_explorer::ContactTracker tracker;
      tracker.observe(snap0);
      auto again = tracker.observe(snap0);
      EXPECT_TRUE(again.empty());
      EXPECT_EQ(mission_explorer::ContactStatus::Pending, tracker.status_of(44));
   }

   TEST(ContactTrackerTest, MultipleContactsDetected)
   {
      mission_explorer::ContactTracker tracker;
      std::vector<mission_explorer::ContactRef> v_contacts1 = tracker.observe(snap2);
      EXPECT_EQ(1, v_contacts1.size());
      std::vector<mission_explorer::ContactRef> v_contacts2 = tracker.observe(snap3);
      EXPECT_EQ(2, v_contacts2.size());
   }
}