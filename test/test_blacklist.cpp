#include <gtest/gtest.h>

#include "rrt_exploration/blacklist.hpp"

using rrt_exploration::Blacklist;

TEST(Blacklist, OnlyNearbyAndOnlyForAWhile)
{
  Blacklist blacklist{0.5, 60.0};
  EXPECT_FALSE(blacklist.contains({1.0, 1.0}, 0.0));
  blacklist.add({1.0, 1.0}, 100.0);
  EXPECT_TRUE(blacklist.contains({1.3, 1.0}, 159.0));
  EXPECT_FALSE(blacklist.contains({1.6, 1.0}, 159.0));
  EXPECT_FALSE(blacklist.contains({1.0, 1.0}, 160.0));
}

TEST(Blacklist, ListsThePlacesToAvoidNow)
{
  Blacklist blacklist{0.5, 60.0};
  blacklist.add({1.0, 1.0}, 0.0);
  blacklist.add({5.0, 1.0}, 30.0);
  EXPECT_EQ(blacklist.places(59.0).size(), 2u);
  ASSERT_EQ(blacklist.places(60.0).size(), 1u);
  EXPECT_EQ(blacklist.places(60.0).front().x, 5.0);
}

TEST(Blacklist, LastsLongerAfterEveryFailure)
{
  Blacklist blacklist{0.5, 60.0};
  blacklist.add({1.0, 1.0}, 0.0);
  blacklist.add({1.1, 1.0}, 100.0);
  EXPECT_TRUE(blacklist.contains({1.0, 1.0}, 219.0));
  EXPECT_FALSE(blacklist.contains({1.0, 1.0}, 220.0));
}
