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

# ROS 自带的 setup.bash 会引用未定义变量（如 AMENT_TRACE_SETUP_FILES），
# 本脚本开了 nounset，所以 source 前后必须临时关掉，否则会直接退出。
source_setup() {
  set +u
  # shellcheck disable=SC1090
  source "$1"
  local rc=$?
  set -u
  return $rc
}

# 1. ROS 2 环境
if ! ls /opt/ros/*/setup.bash >/dev/null 2>&1; then
  fail "/opt/ros 下没有 setup.bash，请先 source 你的 ROS 2 安装"
fi
for setup in /opt/ros/*/setup.bash; do
  source_setup "$setup"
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
source_setup "$ws/install/setup.bash" || fail "source install/setup.bash 失败"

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

# 尺寸与质量：Fusion 导出的 STL 以毫米为单位，经 scale=0.001 才是米。
# 这一节把每个 link 的网格包围盒同时按原始单位和缩放后输出，用来发现单位/scale 错配。
import struct

def stl_bbox(path):
    with open(path, 'rb') as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack('<I', data[80:84])[0]
        if 84 + 50 * n == len(data):
            lo = [float('inf')] * 3
            hi = [float('-inf')] * 3
            for i in range(n):
                xyz = struct.unpack('<3f', data[84 + 50 * i + 12:84 + 50 * i + 24])
                for k in range(3):
                    lo[k] = min(lo[k], xyz[k])
                    hi[k] = max(hi[k], xyz[k])
            return lo, hi
    verts = re.findall(r'vertex\s+(\S+)\s+(\S+)\s+(\S+)', data.decode('utf-8', 'ignore'))
    if not verts:
        return None
    cols = [[float(v[i]) for v in verts] for i in range(3)]
    return [min(c) for c in cols], [max(c) for c in cols]

mass = {}
for e in root:
    if tag(e.tag) != 'link':
        continue
    inertial = e.find('inertial')
    if inertial is not None and inertial.find('mass') is not None:
        mass[e.attrib['name']] = float(inertial.find('mass').attrib['value'])

print('尺寸与质量（包围盒单位 mm；最大边按 scale 换算成 m）:')
print('  %-24s %-22s %-10s %s' % ('link', '包围盒(mm)', '最大边(m)', '质量(kg)'))
total_mass = 0.0
for e in root:
    if tag(e.tag) != 'link':
        continue
    name = e.attrib['name']
    visual = e.find('visual')
    mesh = visual.find('geometry/mesh') if visual is not None else None
    if mesh is None:
        continue
    mm = re.search(r'meshes/([^\s]+\.stl)', mesh.attrib.get('filename', ''))
    if not mm:
        continue
    stl = os.path.join(pkg, 'meshes', mm.group(1))
    if not os.path.isfile(stl):
        continue
    bb = stl_bbox(stl)
    if bb is None:
        print('  %-24s 无法解析 %s' % (name, mm.group(1)))
        continue
    sc = [float(x) for x in mesh.attrib.get('scale', '1 1 1').split()]
    if len(sc) != 3:
        sc = [1.0, 1.0, 1.0]
    dims_mm = [bb[1][k] - bb[0][k] for k in range(3)]
    dims_m = [dims_mm[k] * sc[k] for k in range(3)]
    kg = mass.get(name)
    print('  %-24s %-22s %-10.4f %s' % (
        name,
        'x'.join('%.0f' % d for d in dims_mm),
        max(dims_m),
        '%.3f' % kg if kg is not None else '-'))
    if kg is not None:
        total_mass += kg
    if max(dims_m) < 0.005 or max(dims_m) > 5:
        errs.append('link %s 缩放后最大边 %.4f m，检查 STL 单位与 scale' % (name, max(dims_m)))
print('  合计质量：%.3f kg（未含未声明惯量的 link）' % total_mass)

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

# 7. display.launch.py 载入（可选）
# WSLg 有真实显示时，launch 里的 xcb + llvmpipe 才能创建 GLX 窗口；
# 强制 QT_QPA_PLATFORM=offscreen 会因拿不到 parentWindowHandle 直接失败，不要用。
if [ -n "${DISPLAY:-}" ] && command -v rviz2 >/dev/null 2>&1; then
  launch_log="${report%.log}.launch.log"
  LIBGL_ALWAYS_SOFTWARE=1 MESA_LOADER_DRIVER_OVERRIDE=llvmpipe QT_X11_NO_MITSHM=1 \
    timeout 12 ros2 launch arm_description display.launch.py >"$launch_log" 2>&1
  rc=$?
  if grep -qE 'Unable to create the rendering window|GLXWindow::create' "$launch_log"; then
    fail "RViz2 无法创建渲染窗口，详见 $launch_log"
  elif [ "$rc" -eq 124 ] || [ "$rc" -eq 0 ]; then
    pass "display.launch.py 载入 12 秒无崩溃：$launch_log"
  else
    warn "display.launch.py 退出码 $rc，详见 $launch_log"
  fi
else
  warn "无 DISPLAY 或 rviz2 未安装，跳过显示载入；在 WSLg 或本机桌面里跑 ros2 launch arm_description display.launch.py 复核"
fi

log "=== 验收结束 ==="
log "报告：$report"
log "URDF：$urdf_out"
