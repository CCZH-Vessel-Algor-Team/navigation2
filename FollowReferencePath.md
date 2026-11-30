# feat/FollowReferencePath

本文件只记录本仓库向基线发起 PR 的文件增删。循线行为、参数和未接线项见工作区 `usv_ws_test` 分支 `feat/FollowReferencePath` 的 `docs/FollowReferencePath.md` 第 2 节，这里不重复。

| 项 | 值 |
| --- | --- |
| 本仓库分支 | `feat/FollowReferencePath` |
| 本分支提交 | `4d42e17f0ae7f0b52506c69ae191362581b82b96` |
| 实现基线 | `feat/ccs-humble` `a62a1887bd6f` |
| 本轮 PR 目标 | `feat/ccs-humble`（该仓库没有 `develop`） |
| 删除的文件 | 无 |

比较范围：`git diff a62a1887bd6f...4d42e17f0ae7f0b52506c69ae191362581b82b96`

## 新增

- `nav2_msgs/action/FollowReferencePath.action`
- `nav2_bt_navigator/behavior_trees/follow_reference_path.xml`
- `nav2_bt_navigator/include/nav2_bt_navigator/navigators/follow_reference_path.hpp`
- `nav2_bt_navigator/src/navigators/follow_reference_path.cpp`
- `nav2_behavior_tree/include/nav2_behavior_tree/plugins/action/line_follow_geometry.hpp`
- `nav2_behavior_tree/plugins/action/line_follow_update_action.cpp`
- `nav2_behavior_tree/test/plugins/action/test_line_follow_geometry.cpp`（源文件在，测试 `CMakeLists.txt` 未登记）
- `nav2_colregs_bringup/params/ts_subsystem.yaml`
- `nav2_colregs_bringup/params/ts_subsystem_asymmetric.yaml`
- `nav2_colregs_bringup/test/test_heading_smoothing.py`
- `nav2_colregs_bringup/test/test_speed_sampling.py`
- `nav2_colregs_bringup/test/test_ts_decisions.py`
- `nav2_colregs_bringup/test/test_ts_parameter_contract.py`
- `nav2_rviz_plugins/README.md`
- `nav2_rviz_plugins/include/nav2_rviz_plugins/managed_navigation.hpp`
- `nav2_rviz_plugins/include/nav2_rviz_plugins/usv_autonomy_panel.hpp`
- `nav2_rviz_plugins/include/nav2_rviz_plugins/usv_goal_tool.hpp`
- `nav2_rviz_plugins/src/managed_navigation.cpp`
- `nav2_rviz_plugins/src/usv_autonomy_panel.cpp`
- `nav2_rviz_plugins/src/usv_goal_tool.cpp`
- `nav2_rviz_plugins/test/test_usv_autonomy_panel.cpp`
- `usv_autonomy/`（新包）
- `usv_autonomy_bt/`（新包，含 `trees/task.xml`）

## 调整

- `nav2_msgs/CMakeLists.txt`
- `nav2_msgs/action/ComputePathThroughPoses.action`
- `nav2_msgs/action/ComputePathToPose.action`
- `nav2_msgs/action/FollowPath.action`
- `nav2_msgs/action/NavigateThroughPoses.action`
- `nav2_msgs/action/NavigateToPose.action`
- `nav2_behavior_tree/CMakeLists.txt`
- `nav2_behavior_tree/package.xml`
- `nav2_behavior_tree/nav2_tree_nodes.xml`
- `nav2_behavior_tree/include/nav2_behavior_tree/bt_action_node.hpp`
- `nav2_behavior_tree/include/nav2_behavior_tree/plugins/action/remove_passed_goals_action.hpp`
- `nav2_behavior_tree/plugins/action/follow_path_action.cpp`
- `nav2_behavior_tree/plugins/action/remove_passed_goals_action.cpp`
- `nav2_bt_navigator/CMakeLists.txt`
- `nav2_bt_navigator/include/nav2_bt_navigator/bt_navigator.hpp`
- `nav2_bt_navigator/include/nav2_bt_navigator/navigators/navigate_through_poses.hpp`
- `nav2_bt_navigator/include/nav2_bt_navigator/navigators/navigate_to_pose.hpp`
- `nav2_bt_navigator/src/bt_navigator.cpp`
- `nav2_bt_navigator/src/navigators/navigate_through_poses.cpp`
- `nav2_bt_navigator/src/navigators/navigate_to_pose.cpp`
- `nav2_colregs_alos_controller/include/nav2_colregs_alos_controller/alos_controller.hpp`
- `nav2_colregs_alos_controller/src/alos_controller.cpp`
- `nav2_colregs_bringup/CMakeLists.txt`
- `nav2_colregs_bringup/package.xml`
- `nav2_colregs_bringup/launch/ts_subsystem_launch.py`
- `nav2_colregs_bringup/params/nav2_colregs_params_humble_minimal.yaml`
- `nav2_colregs_bringup/params/nav2_colregs_params_ts_projection_validation.yaml`
- `nav2_planner/src/planner_server.cpp`
- `nav2_rviz_plugins/CMakeLists.txt`
- `nav2_rviz_plugins/package.xml`
- `nav2_rviz_plugins/plugins_description.xml`
- `nav2_rviz_plugins/include/nav2_rviz_plugins/nav2_panel.hpp`
- `nav2_rviz_plugins/src/nav2_panel.cpp`
