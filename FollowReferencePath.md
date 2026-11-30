# feat/FollowReferencePath

本文件只记录本仓库向目标分支发起 PR 的文件增删。循线行为、参数和未接线项见工作区 `usv_ws_test` 分支 `feat/FollowReferencePath` 的 `docs/FollowReferencePath.md` 第 2 节，这里不重复。

| 项 | 值 |
| --- | --- |
| 本仓库分支 | `feat/FollowReferencePath` |
| 实现基线 | `feat/ccs-humble` `a62a1887bd6f` |
| 本轮 PR 目标 | `feat/bt-test-v2` `746794422fcb` |
| 删除的文件 | 无 |

实现时从 `feat/ccs-humble` 拉出。`feat/bt-test-v2` 已经包含上层行为树、`usv_autonomy` 和后续 COLREGS 改动，提交前已把该分支合入。下面的清单是相对 `feat/bt-test-v2` 的评审范围，不再把目标分支上已有的自主任务文件算作新增。

比较范围：`git diff 746794422fcb...HEAD`

## 新增

- `usv_nav_msgs/`：`FollowReferencePath.action`
- `usv_line_follow/`：几何、`LineFollowUpdate`、`FollowReferencePathNavigator`、行为树和几何单测
- `usv_rviz_plugins/`：测绘循线面板
- `usv_autonomy/usv_autonomy/survey_journal.py`
- `usv_autonomy/test/test_survey_journal.py`

## 调整

- `nav2_behavior_tree/include/nav2_behavior_tree/bt_action_server_impl.hpp`（行为树客户端节点继承 `use_sim_time`）
- `nav2_bt_navigator/include/nav2_bt_navigator/navigator.hpp`（增加 `NavigatorPlugin`）
- `nav2_bt_navigator/include/nav2_bt_navigator/bt_navigator.hpp`
- `nav2_bt_navigator/src/bt_navigator.cpp`（`extra_plugin_lib_names` 与 `navigator_plugins`）
- `nav2_bt_navigator/CMakeLists.txt`
- `nav2_bt_navigator/package.xml`
- `nav2_colregs_alos_controller/include/nav2_colregs_alos_controller/alos_controller.hpp`
- `nav2_colregs_alos_controller/src/alos_controller.cpp`
- `nav2_colregs_bringup/params/nav2_colregs_params_humble_minimal.yaml`
- `usv_autonomy/README.md`
- `usv_autonomy/package.xml`（依赖 `usv_nav_msgs`）
- `usv_autonomy/launch/autonomy.launch.py`（加载循线插件）
- `usv_autonomy/config/autonomy.yaml`（增加 `survey.*`）
- `usv_autonomy/test/test_contracts.py`
- `usv_autonomy/usv_autonomy/lifecycle.py`（接受 `SURVEY`）
- `usv_autonomy/usv_autonomy/mission_node.py`（FollowReferencePath 与测绘日志）
- `usv_autonomy_bt/src/task_tree.cpp`（`survey` 条件）
- `usv_autonomy_bt/trees/task.xml`（测绘分支）
