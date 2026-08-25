#include <gtest/gtest.h>
#include "nav2_costmap_panel/costmap_manager.hpp"
TEST(NamespaceHandling, NormalizesRootAndNestedNamespaces)
{
  EXPECT_EQ(nav2_costmap_panel::CostmapManager::normalizeNamespace(""), "");
  EXPECT_EQ(nav2_costmap_panel::CostmapManager::normalizeNamespace("/"), "");
  EXPECT_EQ(nav2_costmap_panel::CostmapManager::normalizeNamespace("robot1"), "/robot1");
  EXPECT_EQ(nav2_costmap_panel::CostmapManager::normalizeNamespace("/fleet/robot1/"), "/fleet/robot1");
}
TEST(NamespaceHandling, ResolvesCostmapNodes)
{
  EXPECT_EQ(nav2_costmap_panel::CostmapManager::costmapNode("/", "local"), "/local_costmap/local_costmap");
  EXPECT_EQ(nav2_costmap_panel::CostmapManager::costmapNode("robot1", "global"), "/robot1/global_costmap/global_costmap");
}
