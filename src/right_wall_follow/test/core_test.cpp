#include <gtest/gtest.h>
#include "right_wall_follow/core.hpp"
TEST(Control,RightSigns){EXPECT_GT(rw::steering(.35,0,.425),0);EXPECT_LT(rw::steering(.6,0,.425),0);EXPECT_GT(rw::steering(.425,.2,.425),0);}
TEST(Perception,RightOnly){std::vector<rw::Point> a;for(int i=0;i<20;i++)a.push_back({i*.05,-.425});auto w=rw::fit(a);EXPECT_NEAR(w.distance,.425,1e-8);EXPECT_NEAR(w.heading,0,1e-8);for(auto &p:a)p.y=.425;EXPECT_EQ(rw::fit(a).confidence,0);}
TEST(Perception,Heading){std::vector<rw::Point>a;for(int i=0;i<20;i++)a.push_back({i*.05,-.5+i*.01});EXPECT_GT(rw::fit(a).heading,0);}
TEST(Freshness,RejectFutureAndStale){EXPECT_FALSE(rw::fresh(-.01,.4));EXPECT_FALSE(rw::fresh(.4,.4));EXPECT_TRUE(rw::fresh(.1,.4));}
