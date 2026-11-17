# 尝试将TEB与DWA作为baseline

## 上下文
- 大棚的大致信息看/home/ylubt2204/tomato_ws/docs/基本信息/tomato_frame.md
- 目前大棚导航已经有critic，fused，clearance以及原始navdp四种模式。
- 为了在我的毕业论文里有可对比性（因为navdp也算是一个局部规划的范畴，所以师兄让我与TEB与DWA对比效果，如果效果都没有这两个经典好，就放弃这个方向了），需要你着手在我的大棚场景里部署TEB与DWA，来与navdp效果做一下对比
- TEB具体是Trajectory modification considering dynamic constraints of autonomous robots这篇论文的方法
- DWA具体是The dynamic window approach to collision avoidance这篇论文的方法

## 本次需求
- 由于TEB与DWA是局部规划的算法，全局规划部分你就用A*或者Dijkstra吧，或者你有更好的方案可以告诉我，我来拍板。
- 本次暂不需要你对齐benchmark评测等事项，只需要你能让我在我的大棚场景里跑起来这两个经典局部规划就行。

## 限制
- 由于本次只是让你新增两个局部规划来与现在的navdp对比，所以不要把新增的东西与现在以及搞好的东西搞混乱，以免现在搞好的都用不了。做好隔离。
- 不允许修改场景以及navdp服务端客户端等与你增加TEB与DWA无关的东西。