# 尝试将TEB与DWA作为baseline

## 上下文
- 大棚的大致信息看/home/ylubt2204/tomato_ws/docs/基本信息/tomato_frame.md
- 目前大棚导航已经有critic，fused，clearance以及原始navdp四种模式。
- 为了在我的毕业论文里有可对比性（因为navdp也算是一个局部规划的范畴，所以师兄让我与TEB与DWA对比效果，如果效果都没有这两个经典好，就放弃这个方向了），需要你着手在我的大棚场景里部署TEB与DWA，来与navdp效果做一下对比
- TEB具体是Trajectory modification considering dynamic constraints of autonomous robots这篇论文的方法
- DWA具体是The dynamic window approach to collision avoidance这篇论文的方法

## 本次需求
- 由于TEB与DWA是局部规划的算法，全局规划部分你就用