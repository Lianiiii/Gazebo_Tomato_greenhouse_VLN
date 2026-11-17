# 解决teb目前无避障能力

## 上下文
- teb的构建已经完成，看/home/ylubt2204/tomato_ws/docs/prompt/baseline/TEB与DWA接入大棚.md
- 在尝试./run_teb_local.sh --goal_x 2.86 --goal_y 5.8的时候，发现bot丝毫没有避障能力，只是单纯的往目标出直走。
- 初步怀疑是你构建中的哪些地方没搞好。

## 需求
- 需要你自行排查原因，并解决。

## 限制
- 不要影响到已经构建好的navdp_pointgoal等代码。我只是需要把TEB接入大棚尝试效果，测试TEB的效果。