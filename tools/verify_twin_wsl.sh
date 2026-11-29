#!/usr/bin/env bash
# 任务 E：整机数字孪生在 ROS 2 下的验收。
# 在 WSL 里运行：
#   bash /mnt/a/Develop/esp-robot/tools/verify_twin_wsl.sh
# 如果工作区不在默认位置：
#   TWIN_WS=/你的/ros2_ws bash /mnt/a/Develop/esp-robot/tools/verify_twin_wsl.sh
# 检查项：colcon build、xacro 展开、URDF 结构/mesh、robot_state_publisher 加载、
#         mimic 参数输出。RViz headless 为可选项，失败只告警。

set -u

stamp=$(date +%Y%m%d_%H%M%S)
report="/tmp/twin_verify_${stamp}.log"
log()  { printf '%s\n' "$*" | tee -a "$report"; }
fail() { log "FAIL: $*"; log "报告：$report"; exit 1; }
pass() { log "PASS: $*"; }
warn() { log "WARN: $*"; }

log "=== 任务 E / ROS 2 验收 $(date) ==="

# 1. ROS 2 环境
if ! ls /opt/ros/*/setup.bash >/dev/null 2>&1; then
  fail "/opt/ros 下没有 setup.bash，请先 source 你的 ROS 2 安装"
fi
for setup in /opt/ros/*/setup.bash; do
  # shellcheck disable=SC1090
  source "$setup"
done
log "ROS_DISTRO=${ROS_DISTRO:-<未设置>}"
command -v colcon >/dev/null 2>&1 || fail "colcon 不在 PATH 里"
command -v xacro  >/dev/null 2>&1 || fail "xacro 不在 PATH 里"

# 2. 工作区
ws="${TWIN_WS:-}"
if [ -z "$ws" ]; then
  for cand in \
    "$HOME/ros2_ws" \
    /mnt/a/Develop/esp-robot/pc/arm_stack/ros2_ws \
    /mnt/d/OneDrive/Design/3D/机械臂/ros2_ws; do
    [ -d "$cand/src/arm_description" ] && ws="$cand" && break
  done
fi
[ -n "$ws" ] || fail "找不到 arm_description 包，请设置 TWIN_WS"
log "工作区：$ws"

# 3. 编译
log "--- colcon build ---"
( cd "$ws" && colcon build --packages-select arm_description ) 2>&1 | tee -a "$report" \
  || fail "colcon build 失败"
pass "colcon build"
# shellcheck disable=SC1090
source "$ws/install/setup.bash" || fail "source install/setup.bash 失败"

# 4. xacro 展开
pkg="$ws/src/arm_description"
xacro_in="$pkg/urdf/机械臂.xacro"
urdf_out="${report%.log}.urdf"
[ -f "$xacro_in" ] || fail "找不到 $xacro_in"
xacro "$xacro_in" -o "$urdf_out" 2>&1 | tee -a "$report" || fail "xacro 展开失败"
pass "xacro 展开：$urdf_out"

# 5. URDF 结构与 mesh
log "--- URDF 结构 ---"
python3 - "$urdf_out" "$pkg" <<'PY' 2>&1 | tee -a "$report"
import os, re, sys
import xml.etree.ElementTree as ET

urdf, pkg = sys.argv[1], sys.argv[2]
root = ET.parse(urdf).getroot()
tag = lambda t: t.split('}')[-1]
links = [e.attrib['name'] for e in root if tag(e.tag) == 'link']
joints = [e for e in root if tag(e.tag) == 'joint']
names = {e.attrib.get('name') for e in joints}
link_set = set(links)
children = {e.find('child').attrib['link'] for e in joints if e.find('child') is not None}
roots = link_set - children

errs = []
if len(link_set) != len(links):
    errs.append('重复 link')
if len(roots) != 1 or 'base_link' not in roots:
    errs.append('根节点异常: %s' % sorted(roots))
for e in joints:
    for role in ('parent', 'child'):
        node = e.find(role)
        if node is not None and node.attrib['link'] not in link_set:
            errs.append('joint %s 的 %s 指向不存在的 link' % (e.attrib.get('name'), role))

missing = []
for e in root.iter():
    if tag(e.tag) != 'mesh':
        continue
    fn = e.attrib.get('filename', '')
    m = re.search(r'meshes/([^\s]+\.stl)', fn)
    if not m:
        errs.append('无法解析 mesh 路径: %s' % fn)
        continue
    if not os.path.isfile(os.path.join(pkg, 'meshes', m.group(1))):
        missing.append(m.group(1))

mimics = []
for e in joints:
    m = e.find('mimic')
    if m is not None:
        mimics.append('%s <- %s (multiplier=%s, offset=%s)' % (
            e.attrib.get('name'), m.attrib.get('joint'),
            m.attrib.get('multiplier', '1'), m.attrib.get('offset', '0')))
        if m.attrib.get('joint') not in names:
            errs.append('mimic 指向不存在的 joint: %s' % m.attrib.get('joint'))

print('link=%d joint=%d root=%s' % (len(links), len(joints), sorted(roots)))
print('mimic 关节（需对照实物确认符号）:')
for line in mimics:
    print('  ' + line)
if missing:
    errs.append('缺失 STL: %s' % ', '.join(sorted(set(missing))))
if errs:
    for e in errs:
        print('ERROR: ' + e)
    sys.exit(1)
print('URDF 结构与 mesh 全部通过')
PY
rc=${PIPESTATUS[0]}
[ "$rc" -eq 0 ] || fail "URDF 结构检查失败"
pass "URDF 结构与 mesh"

# 6. robot_state_publisher 加载
log "--- robot_state_publisher 加载 ---"
if command -v ros2 >/dev/null 2>&1; then
  timeout 5 ros2 run robot_state_publisher robot_state_publisher \
    --ros-args -p robot_description:="$(cat "$urdf_out")" 2>&1 | tee -a "$report"
  rc=${PIPESTATUS[0]}
  if [ "$rc" -eq 124 ] || [ "$rc" -eq 0 ]; then
    pass "robot_state_publisher 正常加载（5 秒未异常退出）"
  else
    fail "robot_state_publisher 加载失败（退出码 $rc）"
  fi
else
  warn "ros2 命令不在 PATH，跳过加载验证"
fi

# 7. RViz headless（可选）
if command -v rviz2 >/dev/null 2>&1; then
  QT_QPA_PLATFORM=offscreen timeout 8 rviz2 2>&1 | tee -a "$report"
  rc=${PIPESTATUS[0]}
  if [ "$rc" -eq 124 ] || [ "$rc" -eq 0 ]; then
    pass "RViz2 headless 启动正常"
  else
    warn "RViz2 headless 未能启动（退出码 $rc），需要图形环境复核"
  fi
else
  warn "rviz2 不在 PATH，跳过；安装 ros-<distro>-rviz2 后可复核"
fi

log "=== 验收结束 ==="
log "报告：$report"
log "URDF：$urdf_out"
