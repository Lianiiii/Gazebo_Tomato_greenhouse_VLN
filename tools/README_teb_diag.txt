# 请本地执行（诊断 + 清理 baseline 半残 build）：
#
#   cd ~/tomato_ws
#   bash tools/diag_teb_cv_bridge.sh
#   rm -rf build/tomato_bot_nav2_baseline install/tomato_bot_nav2_baseline
#   # 若仍有 egg-info：
#   rm -rf src/tomato_bot_nav2_baseline/*.egg-info build/tomato_bot_nav2_baseline/*.egg-info 2>/dev/null
#
# 把 diag 输出贴回即可。我这边同时给 TEB 打 Humble 兼容补丁。
