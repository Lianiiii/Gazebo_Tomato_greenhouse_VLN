# 尝试TEB接入大棚

## 上下文
- 大棚的大致信息看/home/ylubt2204/tomato_ws/docs/基本信息/tomato_frame.md
- 目前大棚导航已经有critic，fused，clearance以及原始navdp四种模式
- 上次尝试/home/ylubt2204/tomato_ws/docs/prompt/baseline/尝试与TEB与DWA比较局部导航效果.md
- 上次尝试失败了，本次更换思路与目标
- TEB的github链接在这https://github.com/rst-tu-dortmund/teb_local_planner/tree/ros2-master

## 本次需求
- 本次不用像上次一样一次性构建那么多，本次的目标只有一个：把TEB局部规划接入大棚
- 上次接入TEB陷入了必须提前slam建图然后AMCL定位与A*给出全局路径然后TEB再沿路走这一系列复杂操作的误区了。我刚刚查询到不需要前三步这些也能接入TEB。具体而言：TEB只需要三样东西：局部代价地图，参考路径，机器人当前位姿。局部代价地图你就用当前帧的深度点云实时生成，随车移动；参考路径即从当前位置到我给定的目标点之间连一条线；机器人当前位姿用里程计即可（即navdp客户端用的里程计）
- 你可以自行检查接口间的对齐，并对我上面的规划的合理性做出判断。若合理给出规划，若不合理给出合理且正确的规划。

## 限制
- 由于本次只是让你新增两个局部规划来与现在的navdp对比，所以不要把新增的东西与现在已经搞好的东西搞混乱，以免现在搞好的都用不了。做好隔离。
- 不允许修改场景以及navdp服务端客户端等与你增加TEB与DWA无关的东西。