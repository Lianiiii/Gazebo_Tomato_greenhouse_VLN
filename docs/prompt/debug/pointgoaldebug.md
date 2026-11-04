# pointgoaldebug

## 上下文
- 之前的落盘情况看这个/home/ylubt2204/agri_navdp/NavDP/docs/frame/落盘.md
- 现在运行./run_navdp_pointgoal_client.sh --goal_x 12.99 --goal_y 6.04 \
  --safe_mode fused --navdp_root /home/ylubt2204/agri_navdp/NavDP --speed 0.4的时候，如果前面有metal，会出现问题，bot检测到所有轨迹的clearance的分数与navdp原始分数加权后均小于阈值，它原地抽搐。

## 我的需求
- 我需要的效果是，当所有轨迹分数均小于阈值的时候，它选择一个方向旋转，而不是来回摇摆抽搐，当有轨迹安全可通行的时候能正常出发正常走。
- 逻辑你不要变，我要的逻辑还是这个落盘的逻辑，只是我感觉你的控制部分有问题。
- 具体原因还需你自己排查，并解决这个问题

## 新增问题
- 现在又多了两个新增问题：一个是我safemode什么参数都不传，默认的原始navdp，bot根本不动。另外一个问题是，我发现是不是阈值太苛刻的原因或者clearance打分机制没对齐好的原因（具体原因你自己排查）导致bot根本就不敢往前走，一致原地小幅度转，我看navdp的回放，navdpserver端其实给的轨迹以及很好了。你只需要按照他的正常走就行，除非特别近再触发一个方向旋转，而不是动不动就停着。
- navdp服务端的代码在这/home/ylubt2204/agri_navdp/NavDP/baselines/navdp/navdp_server.py，相关代码你自行查阅。但不允许你随便修改navdp服务端的代码，这代码供你参考他的逻辑，你能更好的运行他给的轨迹。
