#!/usr/bin/env bash
# exam_self_check.sh — 方向 A 接口 / QoS / 频率 / 红线自检（ROS 2 Humble）
# 用法:
#   ./exam_self_check.sh              # 接口 + QoS + 频率 + 发布者 + 红线自检
#   ./exam_self_check.sh --watch 40   # 连续 40s 监视最终 cmd_vel：范围 + 断流锁零
set -u

WS="${WS:-$HOME/rc2027_exam/csz_lidar}"
PKG="exam_lidar_student"
SRC="$WS/src/$PKG"
LOG="${LOG:-/tmp/exam_self_check.log}"
MODE="${1:-}"
DURATION="${2:-30}"

source /opt/ros/humble/setup.bash
if [ -f "$WS/install/setup.bash" ]; then
  source "$WS/install/setup.bash"
fi

if [ "$MODE" = "--watch" ]; then
  exec python3 - "$DURATION" <<'PY'
import sys, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

dur = float(sys.argv[1])
TOPIC = '/exam/drive_controller/cmd_vel_unstamped'

class CmdVelWatch(Node):
    def __init__(self):
        super().__init__('selfcheck_cmdvel_watch')
        self.count = 0
        self.vmin = 0.0
        self.vmax = 0.0
        self.wmin = 0.0
        self.wmax = 0.0
        self.violations = 0
        self.moving = False
        self.last_nonzero = None
        self.zero_after = None
        self.create_subscription(Twist, TOPIC, self.on_msg, 50)

    def on_msg(self, msg):
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        now = time.time()
        self.count += 1
        self.vmin = min(self.vmin, v)
        self.vmax = max(self.vmax, v)
        self.wmin = min(self.wmin, w)
        self.wmax = max(self.wmax, w)
        if v < -0.6 - 1e-6 or v > 1.0 + 1e-6 or w < -2.0 - 1e-6 or w > 2.0 + 1e-6:
            self.violations += 1
            print('[FAIL] 速度超限 linear=%.3f angular=%.3f' % (v, w), flush=True)
        moving = abs(v) > 1e-6 or abs(w) > 1e-6
        if moving:
            if not self.moving:
                print('[INFO] MOTION_START linear=%.3f angular=%.3f' % (v, w), flush=True)
            self.moving = True
            self.last_nonzero = now
            self.zero_after = None
        else:
            if self.moving:
                self.moving = False
                self.zero_after = now - self.last_nonzero
                verdict = 'PASS' if self.zero_after <= 2.25 else 'FAIL'
                print('[INFO] ZERO_AFTER %.3f s -> %s (阈值 <= 2.25 s)'
                      % (self.zero_after, verdict), flush=True)

rclpy.init()
node = CmdVelWatch()
end = time.time() + dur
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
print('[INFO] msgs=%d linear=[%.3f, %.3f] angular=[%.3f, %.3f] violations=%d'
      % (node.count, node.vmin, node.vmax, node.wmin, node.wmax, node.violations),
      flush=True)
if node.count == 0:
    print('[RESULT] FAIL (未收到 cmd_vel)', flush=True)
elif node.violations > 0:
    print('[RESULT] FAIL (存在速度超限)', flush=True)
else:
    print('[RESULT] PASS (范围合法)', flush=True)
rclpy.shutdown()
PY
  exit 0
fi

PASS=0
FAIL=0
WARN=0
: > "$LOG"

ok()   { PASS=$((PASS + 1)); printf '[ OK ] %s\n' "$*" | tee -a "$LOG"; }
bad()  { FAIL=$((FAIL + 1)); printf '[FAIL] %s\n' "$*" | tee -a "$LOG"; }
warn() { WARN=$((WARN + 1)); printf '[WARN] %s\n' "$*" | tee -a "$LOG"; }
sec()  { printf '\n===== %s =====\n' "$*" | tee -a "$LOG"; }

count_of() {
  ros2 topic info -v "$1" 2>/dev/null \
    | awk -F': ' -v k="$2" 'index($0, k ": ") == 1 {print $2; exit}'
}

pub_names() {
  ros2 topic info -v "$1" 2>/dev/null \
    | awk '/^Node name:/{n=$3} /^Endpoint type: PUBLISHER/{print n}'
}

sub_names() {
  ros2 topic info -v "$1" 2>/dev/null \
    | awk '/^Node name:/{n=$3} /^Endpoint type: SUBSCRIPTION/{print n}'
}

durability_of() {
  ros2 topic info -v "$1" 2>/dev/null | grep -m1 -oE 'Durability: [A-Z_]+'
}

echo_field() {
  local topic="$1" field="$2"
  shift 2
  local out
  out=$(timeout 12 ros2 topic echo "$topic" --once --field "$field" "$@" 2>/dev/null \
        | head -n 1 | tr -d '"\r' | awk '{$1=$1; print}')
  if [ -z "$out" ] && [ "$#" -eq 0 ]; then
    out=$(timeout 12 ros2 topic echo "$topic" --once --field "$field" \
          --qos-reliability best_effort --qos-durability volatile 2>/dev/null \
          | head -n 1 | tr -d '"\r' | awk '{$1=$1; print}')
  fi
  printf '%s' "$out"
}

measure_hz() {
  local topic="$1" window="${2:-30}" tmo="${3:-15}" out
  out=$(timeout "$tmo" ros2 topic hz "$topic" --window "$window" \
        --qos-reliability best_effort --qos-durability volatile 2>/dev/null \
        | awk '/average rate:/{r=$3} END{if (r=="") r=0; printf "%.3f", r}')
  case "$out" in
    0|0.000|"")
      out=$(timeout "$tmo" ros2 topic hz "$topic" --window "$window" 2>/dev/null \
            | awk '/average rate:/{r=$3} END{if (r=="") r=0; printf "%.3f", r}')
      ;;
  esac
  printf '%s' "${out:-0.000}"
}

ge() {
  awk -v a="$1" -v b="$2" 'BEGIN{exit !(a+0 >= b+0)}'
}

check_topic() {
  local topic="$1" expected="$2" line got
  line="$(ros2 topic list -t 2>/dev/null | grep -F "$topic [" | head -n 1)"
  if [ -z "$line" ]; then
    bad "话题缺失: $topic"
    return
  fi
  got="$(printf '%s' "$line" | sed -E 's/^.* \[(.*)\]$/\1/')"
  if [ "$got" = "$expected" ]; then
    ok "话题存在: $topic [$got]"
  else
    bad "话题类型不符: $topic 期望 $expected 实际 $got"
  fi
}

check_use_sim_time() {
  local node="$1" v
  if ! ros2 node list 2>/dev/null | grep -qx "$node"; then
    warn "节点未运行: $node（跳过 use_sim_time 检查）"
    return
  fi
  v="$(ros2 param get "$node" use_sim_time 2>/dev/null | awk '{print $NF}')"
  case "$v" in
    True|true) ok "use_sim_time=true: $node" ;;
    *) bad "use_sim_time 非 true: $node -> '${v:-?}'" ;;
  esac
}

sec "0. 环境与节点"
if ! command -v ros2 >/dev/null 2>&1; then
  echo "[FAIL] ros2 不可用"
  exit 1
fi
if ! ros2 node list >/dev/null 2>&1; then
  echo "[FAIL] ROS 图不可用（domain / RMW 配置错误？）"
  exit 1
fi
NODES="$(ros2 node list 2>/dev/null)"
if [ -z "$NODES" ]; then
  bad "ros2 node list 为空（仿真/SLAM/Nav2/mission 未启动？）"
else
  ok "已发现 $(printf '%s\n' "$NODES" | grep -c .) 个节点"
  printf '%s\n' "$NODES" | tee -a "$LOG"
fi

sec "1. use_sim_time=true 与 /clock"
for n in /slam_toolbox /velocity_smoother /controller_server /planner_server \
         /bt_navigator /behavior_server /exam_localization_relay /exam_mission_node; do
  check_use_sim_time "$n"
done
if ros2 topic list 2>/dev/null | grep -qx '/clock'; then
  ck="$(measure_hz /clock 20 10)"
  if ge "$ck" 1; then
    ok "/clock 运行中 (${ck} Hz)"
  else
    bad "/clock 频率异常 (${ck} Hz)"
  fi
else
  bad "缺少 /clock（use_sim_time 仿真时间未发布）"
fi


sec "2. 话题存在与类型"
check_topic "/exam/drive_controller/cmd_vel_unstamped" "geometry_msgs/msg/Twist"
check_topic "/exam/localization/pose"                 "geometry_msgs/msg/PoseStamped"
check_topic "/exam/localization/path"                 "nav_msgs/msg/Path"
check_topic "/exam/mission/status"                    "std_msgs/msg/String"
check_topic "/exam/scan"                              "sensor_msgs/msg/LaserScan"
check_topic "/map"                                    "nav_msgs/msg/OccupancyGrid"
check_topic "/exam/mission/goal"                      "geometry_msgs/msg/PoseStamped"
check_topic "/exam/nav/arrived"                       "std_msgs/msg/Bool"

sec "3. QoS / Durability"
dm="$(durability_of /map)"
case "$dm" in
  *TRANSIENT_LOCAL*) ok "/map 发布端 Durability: $dm" ;;
  *) bad "/map 未使用 TRANSIENT_LOCAL（实际: ${dm:-无}）" ;;
esac
if pub_names /map | grep -qx 'slam_toolbox'; then
  ok "/map 发布者包含 slam_toolbox"
else
  bad "/map 发布者异常（实际: $(pub_names /map | tr '\n' ' ')）"
fi

da="$(durability_of /exam/nav/arrived)"
case "$da" in
  *TRANSIENT_LOCAL*) ok "/exam/nav/arrived 发布端 Durability: $da" ;;
  *) bad "/exam/nav/arrived 未使用 TRANSIENT_LOCAL（实际: ${da:-无}）" ;;
esac
av="$(timeout 12 ros2 topic echo /exam/nav/arrived --once \
      --qos-durability transient_local --qos-reliability reliable 2>/dev/null \
      | grep -m1 'data:' | tr -d '\r')"
if [ -n "$av" ]; then
  ok "arrived 锁存值可读: $av"
else
  warn "未取到 arrived 锁存值（可能尚未到达过）"
fi

sec "4. frame_id"
f="$(echo_field /exam/localization/pose header.frame_id)"
[ "$f" = "map" ] && ok "/exam/localization/pose frame_id=map" \
  || bad "/exam/localization/pose frame_id='${f}'（期望 map）"

f="$(echo_field /map header.frame_id --qos-durability transient_local --qos-reliability reliable)"
[ "$f" = "map" ] && ok "/map frame_id=map" \
  || bad "/map frame_id='${f}'（期望 map）"

f="$(echo_field /exam/scan header.frame_id)"
[ "$f" = "exam_lidar_link" ] && ok "/exam/scan frame_id=exam_lidar_link" \
  || bad "/exam/scan frame_id='${f}'（期望 exam_lidar_link）"

f="$(echo_field /exam/localization/path header.frame_id)"
if [ "$f" = "map" ]; then
  ok "/exam/localization/path frame_id=map"
else
  warn "/exam/localization/path 未取到 frame_id（机器人未移动时可能无消息）: '${f}'"
fi

sec "5. 频率"
hz="$(measure_hz /exam/localization/pose 30 15)"
if ge "$hz" 10.0; then
  ok "/exam/localization/pose ${hz} Hz >= 10"
else
  bad "/exam/localization/pose ${hz} Hz < 10"
fi

hz="$(measure_hz /exam/scan 40 15)"
if ge "$hz" 10.0; then
  ok "/exam/scan ${hz} Hz >= 10"
else
  bad "/exam/scan ${hz} Hz < 10"
fi

hz="$(measure_hz /exam/mission/status 20 12)"
if ge "$hz" 1.0; then
  ok "/exam/mission/status ${hz} Hz"
else
  warn "/exam/mission/status ${hz} Hz（未发布？）"
fi

sec "6. 发布者 / 订阅者"
pc="$(count_of /exam/drive_controller/cmd_vel_unstamped 'Publisher count')"
if [ "${pc:-0}" = "1" ]; then
  if pub_names /exam/drive_controller/cmd_vel_unstamped | grep -qx 'velocity_smoother'; then
    ok "cmd_vel 单发布者: velocity_smoother"
  else
    bad "cmd_vel 发布者不是 velocity_smoother（实际: $(pub_names /exam/drive_controller/cmd_vel_unstamped | tr '\n' ' ')）"
  fi
else
  bad "cmd_vel 发布者数量=${pc:-?}（期望 1）"
fi
sc="$(count_of /exam/drive_controller/cmd_vel_unstamped 'Subscription count')"
if [ "${sc:-0}" -ge 1 ] 2>/dev/null; then
  ok "cmd_vel 订阅者数量: $sc"
else
  bad "cmd_vel 无订阅者（底盘驱动未订阅）"
fi

if pub_names /exam/localization/pose | grep -qx 'exam_localization_relay'; then
  ok "/exam/localization/pose 发布者: exam_localization_relay"
else
  bad "/exam/localization/pose 发布者异常（实际: $(pub_names /exam/localization/pose | tr '\n' ' ')）"
fi

if pub_names /pose | grep -qx 'slam_toolbox' \
   && sub_names /pose | grep -qx 'exam_localization_relay'; then
  ok "定位链: slam_toolbox(/pose) -> exam_localization_relay"
else
  warn "未确认 slam_toolbox -> relay 链路（/pose 发布者: $(pub_names /pose | tr '\n' ' ')；订阅者: $(sub_names /pose | tr '\n' ' ')）"
fi

if pub_names /exam/localization/path | grep -qx 'exam_localization_relay'; then
  ok "/exam/localization/path 发布者: exam_localization_relay"
else
  bad "/exam/localization/path 发布者异常（实际: $(pub_names /exam/localization/path | tr '\n' ' ')）"
fi

if pub_names /exam/mission/status | grep -qx 'exam_mission_node'; then
  ok "/exam/mission/status 发布者: exam_mission_node"
else
  bad "/exam/mission/status 发布者异常（实际: $(pub_names /exam/mission/status | tr '\n' ' ')）"
fi

if pub_names /exam/nav/arrived | grep -qx 'exam_mission_node'; then
  ok "/exam/nav/arrived 发布者: exam_mission_node"
else
  bad "/exam/nav/arrived 发布者异常（实际: $(pub_names /exam/nav/arrived | tr '\n' ' ')）"
fi

if sub_names /exam/mission/goal | grep -qx 'exam_mission_node'; then
  ok "/exam/mission/goal 已由 exam_mission_node 订阅"
else
  bad "/exam/mission/goal 未被 exam_mission_node 订阅（订阅者: $(sub_names /exam/mission/goal | tr '\n' ' ')）"
fi

st="$(timeout 12 ros2 topic echo /exam/mission/status --once 2>/dev/null | tr '\n' ' ')"
if printf '%s' "$st" | grep -q '"arrived"'; then
  ok "mission/status 为 JSON 且包含 arrived 字段"
else
  warn "mission/status 内容无法解析（期望含 \"arrived\"）"
fi

sec "7. velocity_smoother 参数"
vt="$(ros2 param get /velocity_smoother velocity_timeout 2>/dev/null | awk '{print $NF}')"
if awk -v a="${vt:-0}" 'BEGIN{exit !(a+0 >= 2.15 && a+0 <= 2.25)}'; then
  ok "velocity_timeout=${vt}"
else
  bad "velocity_timeout='${vt:-?}'（期望 2.2）"
fi

sec "8. 红线：运行期禁止 Gazebo 真值"
if ros2 topic list 2>/dev/null | grep -qx '/gazebo/model_states'; then
  sub="$(count_of /gazebo/model_states 'Subscription count')"
  if [ "${sub:-0}" = "0" ]; then
    ok "无节点订阅 /gazebo/model_states"
  else
    bad "存在 /gazebo/model_states 订阅者（数量 ${sub}）"
  fi
else
  ok "图中无 /gazebo/model_states"
fi

if ros2 topic list 2>/dev/null | grep -qx '/gazebo/link_states'; then
  sub="$(count_of /gazebo/link_states 'Subscription count')"
  if [ "${sub:-0}" = "0" ]; then
    ok "无节点订阅 /gazebo/link_states"
  else
    bad "存在 /gazebo/link_states 订阅者（数量 ${sub}）"
  fi
fi

bad_nodes="$(ros2 node list 2>/dev/null | grep -iE 'model_state|truth|ground' || true)"
if [ -z "$bad_nodes" ]; then
  ok "节点名无真值相关命名"
else
  bad "疑似真值节点: $(printf '%s' "$bad_nodes" | tr '\n' ' ')"
fi

tf_pubs="$(ros2 topic info /tf -v 2>/dev/null \
  | awk '/^Node name:/{n=$3} /^Endpoint type: PUBLISHER/{print n}' \
  | sort -u | tr '\n' ' ')"
if printf '%s' "$tf_pubs" | grep -qiE 'truth|model_state|ground'; then
  bad "/tf 发布者含可疑真值节点: $tf_pubs"
else
  ok "/tf 发布者: ${tf_pubs:-无}"
fi
if printf '%s' "$tf_pubs" | grep -qw 'slam_toolbox'; then
  ok "map->exam_odom 由 slam_toolbox 发布"
else
  warn "/tf 中未发现 slam_toolbox（map->exam_odom 可能缺失）"
fi

t1="$(timeout 6 ros2 run tf2_ros tf2_echo map exam_odom 2>&1 | grep -m1 'Translation' || true)"
if [ -n "$t1" ]; then
  ok "TF map -> exam_odom 可查"
else
  bad "TF map -> exam_odom 不可查"
fi
t2="$(timeout 6 ros2 run tf2_ros tf2_echo exam_odom exam_base_footprint 2>&1 | grep -m1 'Translation' || true)"
if [ -n "$t2" ]; then
  ok "TF exam_odom -> exam_base_footprint 可查"
else
  bad "TF exam_odom -> exam_base_footprint 不可查"
fi

sec "9. 红线：源码 / 配置扫描"
if [ -d "$SRC" ]; then
  hits="$(grep -rnE '/gazebo/model_states|model_states|get_entity_state|GetEntityState|ground_truth|ground-truth|/gazebo/link_states|get_model_state|get_link_state|GetModelState|GetLinkState|\bp3d\b' \
    "$SRC" --include='*.cpp' --include='*.hpp' --include='*.h' --include='*.py' \
    --include='*.xml' --include='*.xacro' --include='*.yaml' --include='*.yml' 2>/dev/null || true)"
  if [ -z "$hits" ]; then
    ok "源码/配置未出现真值调用关键字"
  else
    bad "源码/配置命中红线关键字: $(printf '%s' "$hits" | tr '\n' '；')"
  fi

  hits="$(grep -rnE 'sendTransform|StaticTransformBroadcaster|TransformBroadcaster' \
    "$SRC" --include='*.cpp' --include='*.hpp' --include='*.py' 2>/dev/null || true)"
  if [ -z "$hits" ]; then
    ok "学生节点未自行广播 TF（map->exam_odom 由 slam_toolbox 发布）"
  else
    warn "发现 TF 广播代码，确认非真值: $(printf '%s' "$hits" | tr '\n' '；')"
  fi

  hits="$(grep -rnE 'create_publisher<geometry_msgs::msg::Twist>|create_publisher<.*Twist' \
    "$SRC/src" 2>/dev/null || true)"
  if [ -z "$hits" ]; then
    ok "学生节点不发布 Twist/cmd_vel"
  else
    bad "学生节点自行发布 cmd_vel: $(printf '%s' "$hits" | tr '\n' '；')"
  fi

  osrc="$(grep -rn 'odometry_source' "$SRC/urdf" 2>/dev/null || true)"
  if printf '%s' "$osrc" | grep -q '>0<'; then
    ok "差速驱动里程计来源为编码器 (odometry_source=0)"
  else
    warn "未确认 odometry_source=0（禁止 world 真值里程计）"
  fi
else
  warn "未找到源码目录 $SRC"
fi


sec "汇总"
printf 'PASS=%d  FAIL=%d  WARN=%d  （日志: %s）\n' "$PASS" "$FAIL" "$WARN" "$LOG" | tee -a "$LOG"
if [ "$FAIL" -eq 0 ]; then
  printf '[RESULT] PASS（硬性检查全部通过）\n' | tee -a "$LOG"
  exit 0
else
  printf '[RESULT] FAIL（%d 项失败，见上方 [FAIL]）\n' "$FAIL" | tee -a "$LOG"
  exit 1
fi
