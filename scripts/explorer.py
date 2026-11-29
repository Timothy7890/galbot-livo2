#!/usr/bin/env python3
"""自主建图（随每次录制由 record.sh 启动）：录制期间一直建 2D 栅格；进入自主建图后机器人自己走遍封闭场地。

    FAST-LIVO2 位姿 /aft_mapped_to_init + Mid-360 /livox/lidar → explore_grid.Grid（2D 占据栅格）
    → 每秒找一次边界、选目标、规划路径 → 10 Hz 跟随路径 → 速度发给 7011 遥控服务 /api/cmd

底盘只由 7011（web/teleop_server.py）控制：避障（Mid-360 + 超声波）、加减速限制、心跳停车、急停都在那里。

状态：
    idle      录制中、未进入自主建图：只建栅格，不发任何速度
    spin      刚进入（本次录制第一次）：原地转一圈看清四周
    explore   按所选策略（分区清扫 / 顺序清扫 / 就近清扫 / 均衡，见 explore_grid.STRATEGIES）选边界（已知可通行与未知的交界）前往
    home      没有可去的边界或超过时长上限：返回录制起点
    countdown 已回到起点、退出自主建图：STOP_COUNTDOWN 秒内没人取消就停止录制
    error     位姿跳变（定位跑飞）等，已退出自主建图，可检查后重新进入

进入 / 退出 / 取消停止：POST /enable（可带 {"strategy": ...}）、/disable、/cancel（web/server.py 转发自 7010 页面）。
禁行线（人工在地图上画的"墙"，用来圈定采集范围）：POST /fence {"a": [x, y], "b": [x, y]}、/fence/delete {"id"}、/fence/clear；
规划时把线当障碍（explore_grid.apply_fences），线另一侧的边界到不了就不去。存在 <录制目录>/fences.json，生成导航地图时带过去。
7011 上有人按方向键（人工接管）立即退出自主建图；7011 急停期间暂停，解除后继续。
卡住（一段时间几乎没动或一直被避障挡住）：后退一点、把目标拉黑、换下一个。位姿中断则暂停。
定位监控：FAST-LIVO2 的里程计带数据时间戳（改过的 FAST-LIVO2），位姿比数据落后超过 MAX_POSE_LAG（处理不过来）就暂停等它追上，
否则会拿着几秒前的位姿控制，转过头再往回修，越转越乱；点云与同一时刻的位姿配对再建栅格；
朝向变化与 IMU 陀螺仪积分（按数据时间对齐）不一致（定位跑飞的早期征兆），立即退出；
原地打转（陀螺仪显示短时间转了很多圈却几乎没走）按卡住处理，反复出现则退出。

状态在 http://127.0.0.1:7013/state（JSON）与 /grid.png（栅格图）。
"""
import json
import math
import os
import subprocess
import sys
import threading
import time
import urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[_v] = "1"     # numpy 单线程，不与 FAST-LIVO2 抢核

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2

PROJECT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_DIR / "web"))
import explore_grid as eg      # noqa: E402
from safety import Safety      # noqa: E402

TELEOP = "http://127.0.0.1:7011/api/cmd"
TELEOP_SCAN = "http://127.0.0.1:7011/api/scan"     # 7011 避障用的障碍点（底盘系），脱困时朝远离最近障碍的方向挪
PORT = 7013
V_MAX = float(os.environ.get("EXPLORE_V", "0.4"))      # m/s
W_MAX = float(os.environ.get("EXPLORE_W", "0.8"))      # rad/s
TIME_LIMIT = float(os.environ.get("EXPLORE_MINUTES", "30")) * 60    # 每次进入自主建图的时长上限
STOP_COUNTDOWN = 120        # 完成后这么久没人取消就停止录制 (s)
LOOKAHEAD = max(0.9, 3.0 * V_MAX)   # 纯追踪前视距离 (m)：约 3 s 的行程，速度越快看得越远，走得越稳
TURN_GAIN = 1.2             # 车头朝向前进方向的转向增益
TURN_IN, TURN_OUT = math.radians(45), math.radians(15)   # 偏离超过 45° 先原地转向，转到 15° 内再走（滞回）
MIN_TURN_W = 0.3            # 原地转向的最小角速度，避免转到最后拖拖拉拉 (rad/s)
ROT_BLOCKED = 0.3           # 7011 把转向限到原来的这个比例以下，视为此处转不开
ROT_FREE = 0.6              # 转向被限到这个比例以下就不停下来原地转：沿路线平移着走（车头不必朝前），边走边按允许的速度转
SHIFT_V = 0.2               # 那样平移时的速度上限 (m/s)：横着、倒着走，慢一点
TIGHT_AFTER, TIGHT_TIME = 0.8, 4.0     # 前进被避障停死这么久，之后这么长时间改为"贴着路线走"
TIGHT_LOOKAHEAD = 0.4       # 贴着路线走时的前视距离 (m)：平时前视 1 m 左右、走的是弦，过拐点会比规划的路线更靠内侧，
                            # 车身通道（0.7 m 宽）就可能擦到墙角被停死；规划的路线本身是留了余量的，照着它走就过得去
DOOR_V = 0.25               # 穿门速度上限 (m/s)
DOOR_ENTER = 0.25           # 离门前预备点这么近（沿门的轴线）就进入穿门 (m)
DOOR_ALIGN = math.radians(12)       # 穿门前车头与门的轴线对到这个角度以内
DOOR_ALIGN_WAIT = 3.0       # 在预备点对正时一直被避障挡着转不动，超过这么久就不对了，按当前朝向平移穿过去 (s)
DOOR_LAT_GAIN, DOOR_LAT_MAX = 1.5, 0.2      # 穿门时偏离中线：横移修正（不转车头），增益 (1/s) 与速度上限 (m/s)
DOOR_LAT_TOL = 0.15         # 偏离中线超过这么多就先不往前（只横移对中）：斜着往门里走，车身通道会扫到门框被避障停住 (m)
DOOR_YAW_GAIN, DOOR_W_MAX = 1.5, 0.4        # 穿门时车头朝向的小修正
# 窄门（explore_grid.INFLATE_SLIM：车身两侧各只有 5–10 cm）：更慢，对得更正、更中才往前；7011 的运动通道余量同时收窄（narrow）
SLIM_V = 0.15               # 穿窄门速度上限 (m/s)
SLIM_ALIGN = math.radians(4)        # 车头与门的轴线对到这个角度以内才进（车身前角每偏 1° 往外多占 0.5 cm）
SLIM_LAT_TOL = 0.06         # 偏离中线超过这么多就先不往前 (m)
SLIM_SCAN_BACK = 0.45       # 按实际障碍对中时，车身后面看这么远 (m)（车身本身 0.3）
SLIM_LAT_MAX = 0.1          # 穿窄门时横移修正的速度上限 (m/s)
SLIM_SIDE_CAP = 0.5         # 一侧障碍比这更远就按这么远算 (m)
SLIM_SCAN_PERIOD = 0.1      # 读障碍点的间隔 (s)
SLIM_KTH = 3                # 每侧取第几近的障碍点
SLIM_MEDIAN = 5             # 偏离与净宽取最近这么多次测量的中位数（单帧有 ±4 cm 的抖动，横移指令会跟着左右跳）
SLIM_W_MAX = 0.12           # 穿窄门时车头修正的角速度上限 (rad/s)
SLIM_SCAN_ANGLES = [math.radians(d) for d in (0, -1, 1, -2, 2, -3, 3, -4, 4, -5, 5, -6, 6)]     # 实时量门洞时试的方向（相对地图上的轴线）
SLIM_LIVE_MIN = 0.66        # 实时雷达量出的门洞净宽小于这么多就不进 (m)：地图上量的是建图时的门，此刻门可能关小了、门口多了东西
SLIM_REFUSE_WAIT = 3.0      # 连续这么久都不够宽，放弃这扇门（按"卡住"处理：退开、换目标）(s)
CTRL_LOG_PERIOD = 0.5       # 控制记录（explore_ctrl.jsonl）的间隔 (s)
ARRIVE = 0.3                # 到达目标的距离 (m)
REPLAN = 1.0                # 重新规划间隔 (s)
STUCK_TIME, STUCK_DIST = 8.0, 0.05  # 这么久内移动不到这么远算卡住
BLOCKED_TIME = 4.0          # 一直被避障挡住这么久算卡住
BACKOFF_TIME, BACKOFF_V = 1.5, 0.12     # 卡住后朝远离最近障碍的方向退开
CORNER_SNAP = 0.35          # 离下一个拐点还远于此时，前视点不越过拐点：到拐点（宽敞处）再转，不切内角贴上障碍 (m)
ESCAPE_V = 0.12             # 转不开时远离最近障碍平移的速度 (m/s)
POSE_STALE, POSE_JUMP = 0.5, 0.3    # 位姿超过 0.5 s 没更新暂停；相邻两帧跳变超过 0.3 m 视为定位跑飞
MAX_POSE_LAG = 0.8          # 位姿的数据时间比现在落后超过此值就暂停（SDK 传感器数据本身约晚 0.2 s）(s)
TAKEOVER = 0.5              # 7011 这么久内收到过网页的指令，视为人工接管 (s)
YAW_CHECK_WIN = 3.0         # 朝向一致性检查窗口 (s)
YAW_MAX_DIFF = math.radians(40)     # 窗口内 FAST-LIVO2 与陀螺仪的朝向变化相差超过此值，判定定位跑飞
                                    # （实测正常探索中最大 28°，23:37 那次跑飞开始时 49° 并迅速增大到 100° 以上）
SPIN_WIN, SPIN_ANGLE, SPIN_DIST = 30.0, math.radians(540), 1.0   # 30 s 内实际转了 540° 以上、走了不到 1 m：原地打转
SPIN_MAX = 3                # 本次进入后打转这么多次就退出
SCAN_EVERY = 2              # 每 2 帧点云更新一次栅格（5 Hz）
STRATEGY = os.environ.get("EXPLORE_STRATEGY", "region")   # 默认选目标策略，7010 进入时可另选
DRY_RUN = os.environ.get("EXPLORE_DRY_RUN") == "1"   # 只算不动：不向 7011 发速度，用于检查流程


def quat_R(qx, qy, qz, qw):
    return np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                     [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                     [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def densify(corners, step=0.1):
    """拐点之间每 step 米插一个点。返回插值后的点列表与各拐点在其中的下标。"""
    out, idx = [corners[0]], [0]
    for a, b in zip(corners, corners[1:]):
        n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
        idx.append(len(out) - 1)
    return out, idx


def scan_points():
    """7011 避障此刻用的障碍点（底盘系，Nx2）；读不到返回 None。"""
    try:
        with urllib.request.urlopen(TELEOP_SCAN, timeout=0.2) as r:
            pts = json.loads(r.read()).get("pts") or []
    except (OSError, ValueError):
        return None
    return np.array(pts, float).reshape(-1, 2) if pts else np.zeros((0, 2))


def side_offset(pts, err, ahead):
    """过窄门时按实际看到的障碍对中：返回机器人偏在两侧障碍正中的左边多少 (m，左为正)；两侧都没有近的障碍返回 None。
    pts：底盘系障碍点；err：门的轴线朝向 - 车头朝向；ahead：沿轴线往前看多远 (m)，取到门后预备点为止。
    看的是前面整段门洞两侧各自最靠里的障碍（直着穿过去要从它们中间过），所以在门前预备点就已经对着真正的门洞对中，
    不是走到跟前才发现偏了——门洞里两侧只有几厘米，避障不让再往旁边挪多少。一侧没有障碍时按 SLIM_SIDE_CAP 算。
    地图上的门中线有半格（5 cm）的量化误差，而窄门两侧总共只有十几厘米，所以要看实际的障碍。"""
    if pts is None or not len(pts):
        return None
    # 地图上的轴线（两个预备点的连线，预备点只能落在格心）和真正的门洞能差两三度；门旁有一两米长的隔板时，
    # 差 2° 就会把门洞少算七八厘米。所以在它 ±6° 内再找一次两侧最宽的方向，按那个方向量
    best = None
    for da in SLIM_SCAN_ANGLES:
        c, s = math.cos(-err - da), math.sin(-err - da)         # 底盘系 → 门的轴线系
        ax, ay = c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]
        m = (ax > -SLIM_SCAN_BACK) & (ax < ahead) & (np.abs(ay) > 0.2)
        left, right = ay[m & (ay > 0)], -ay[m & (ay < 0)]
        # 每侧取第 SLIM_KTH 近的点，不取最近的那一个：门框边缘常有个别"拖尾"的飞点飘在门洞里，
        # 取最近点会把 0.8 m 的门量成 0.6–0.77 m 来回跳（20261115_221757）
        kth = lambda v: float(np.partition(v, SLIM_KTH - 1)[SLIM_KTH - 1]) if len(v) >= SLIM_KTH else SLIM_SIDE_CAP
        dl, dr = min(SLIM_SIDE_CAP, kth(left)), min(SLIM_SIDE_CAP, kth(right))
        if best is None or dl + dr > best[0] + 1e-6:
            best = (dl + dr, dl, dr)
    _, dl, dr = best
    if dl >= SLIM_SIDE_CAP and dr >= SLIM_SIDE_CAP:
        return None
    return (dr - dl) / 2, (dl + dr if dl < SLIM_SIDE_CAP and dr < SLIM_SIDE_CAP else None)


def away_from_obstacle(speed):
    """读 7011 当前障碍点，返回朝远离最近障碍点方向的平移速度 (vx, vy)；读不到返回 None。"""
    p = scan_points()
    if p is None or not len(p):
        return None
    x, y = p[int(np.argmin(np.hypot(p[:, 0], p[:, 1])))]
    n = math.hypot(x, y) or 1.0
    return -speed * x / n, -speed * y / n


class Explorer:
    HOME_LABEL = "起点"        # 消息里 home 的叫法；导航（navigator.py）复用本类时为"目标"
    COLLECT_CLOUD = True        # 录制时累积导航地图用的 3D 点云；导航（navigator.py）不存地图，关掉

    def __init__(self):
        p = rospy.get_param("galbot/imu_in_base")
        self.T_b_i = np.eye(4)
        self.T_b_i[:3, :3] = quat_R(*p[3:])
        self.T_b_i[:3, 3] = p[:3]
        self.T_i_b = np.linalg.inv(self.T_b_i)
        self.t_i_l = np.array(rospy.get_param("extrin_calib/extrinsic_T"))   # 雷达在 IMU 系（旋转为单位阵）
        self.T_b_l = self.T_b_i.copy()
        self.T_b_l[:3, 3] = self.T_b_i[:3, :3] @ self.t_i_l + self.T_b_i[:3, 3]
        self.session = rospy.get_param("~session", "")
        self.auto_start = rospy.get_param("~auto_start", False)   # record.sh start --explore：一就绪就进入
        self.safety = Safety()      # 只用它的车身轮廓与自标定结果过滤机器人自身的点

        self.lock = threading.Lock()
        self.grid = None
        self.T_w_i = None           # 最新 IMU 位姿
        self.pose_t = 0.0           # 收到最新位姿的本机时间
        self.pose_stamp = 0.0       # 最新位姿对应的数据时间
        self.odom_hist = deque(maxlen=60)   # [(数据时间, IMU 位姿 4x4)]，点云按时间配对
        self.cloud_q = deque(maxlen=20)     # 等位姿的点云 [(数据时间, 雷达系点)]
        self.integ_lock = threading.Lock()
        # 导航地图用的 3D 点云：与栅格同一批点（已配好位姿），按体素计帧数。每帧只去重、存起来，
        # 合并放在后台线程（cloud_loop）里做，不阻塞回调
        self.cloud_batches = []
        self.cloud_lock = threading.Lock()
        self.cloud_keys, self.cloud_counts = np.empty(0, np.int64), np.empty(0, np.int64)
        self.pose = None            # 底盘 (x, y, yaw)
        self.home = None            # 录制起点
        self.scan_n = 0

        self.state = "idle"
        self.msg = "等待 FAST-LIVO2 位姿"
        self.enabled = False        # 是否处于自主建图（由本程序发速度）
        self.spun = False           # 本次录制是否已环视过
        self.t_enter = 0.0
        self.stop_at = None         # 倒计时结束时间
        self.goal = None            # 世界坐标 (x, y)
        self.turning = False        # 原地转向中（滞回）
        self.slim_doors = set()     # 其中的窄门：门后预备点（世界坐标）的集合
        self.slim_scan_t, self.slim_lat = 0.0, None     # 上次读障碍点的时间、当时算出的偏离
        self.slim_width = None      # 当时量出的门洞净宽 (m)
        self.slim_hist = deque(maxlen=SLIM_MEDIAN)      # 最近几次 side_offset 的结果
        self.slim_refuse_t0 = None  # 实时量出的门洞不够宽，从什么时候开始
        self.narrow = False         # 此刻正在直穿窄门：发给 7011 的指令带 narrow
        self.doors = []             # 路线上的门 [(门前预备点, 门后预备点)]，世界坐标；explore_grid.build_path 给出
        self.mode = ""              # 跟随方式（网页与记录用）：""正常 / turn 原地转向 / shift 转向受限、平移着走 /
                                    # door_align 门前对正 / door 穿门
        self.door_t0 = None         # 开始在门前对正的时间
        self.door_skip = False      # 这扇门对不正（转不动），按当前朝向平移穿过
        self.ctrl_t = 0.0
        self.ctrl_file = None
        self.fences = []            # 禁行线 [{"id", "a": [x, y], "b": [x, y]}]，世界坐标
        self.fence_file = os.path.join(self.session, "fences.json") if self.session else None
        self.load_fences()
        self.corner_passed = None   # 已经"到过跟前"的拐点：之后前视点可以越过它，不再回头瞄它
        self.lin_block_t0 = None    # 前进开始被避障停死的时间
        self.tight_until = 0.0      # 在此之前贴着路线走
        self.corner_idx = []        # 各拐点在 self.path 中的下标
        self.corners = []           # 规划路线的拐点（世界坐标），网页显示用
        self.path = []              # 拐点之间每 0.1 m 插值，跟随用
        self.lat = deque(maxlen=100)    # 最近 100 次向 7011 发指令的耗时 (ms)
        self.timeouts = 0
        self.last_timeout_log = 0.0
        self.frontiers = []
        self.blacklist = []         # 卡住而放弃的目标（世界坐标）
        self.visited = []           # 已到达、但旁边的边界仍看不清的目标（世界坐标），不再去
        self.goals_done = 0
        self.strategy = STRATEGY if STRATEGY in eg.STRATEGIES else "region"
        self.region = None          # 分区清扫的当前分区（块号）
        self.region_switches = 0    # 换分区次数（来回跑的程度）
        self.going_home = False
        self.grid_png = b""
        self.grid_meta = None
        self.feedback = {}          # 7011 最近一次返回
        self.gyro_yaw = 0.0         # 陀螺仪 z 轴积分的朝向（IMU z 轴与底盘 z 轴一致）
        self.gyro_t = None
        self.gyro_hist = deque(maxlen=4000)  # [(数据时间, 积分朝向)]，约 20 s
        self.yaw_hist = deque()     # [(时间, FAST-LIVO2 朝向（展开）, 陀螺仪朝向, x, y)]
        self.livo_yaw = None        # FAST-LIVO2 朝向展开后的值
        self.spins = 0
        self.cmd = (0.0, 0.0, 0.0)

    # ------------------------------------------------------------ 输入
    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        T = np.eye(4)
        T[:3, :3] = quat_R(q.x, q.y, q.z, q.w)
        T[:3, 3] = (p.x, p.y, p.z)
        T_w_b = T @ self.T_i_b
        pose = (T_w_b[0, 3], T_w_b[1, 3], math.atan2(T_w_b[1, 0], T_w_b[0, 0]))
        stamp = msg.header.stamp.to_sec()
        with self.lock:
            jump = math.hypot(pose[0] - self.pose[0], pose[1] - self.pose[1]) if self.pose else 0.0
            if jump > POSE_JUMP and self.enabled:
                self.fail(f"FAST-LIVO2 位姿跳变 {jump:.2f} m，疑似定位跑飞，已退出自主建图（录制继续）")
            self.T_w_i, self.pose, self.pose_t, self.pose_stamp = T, pose, time.time(), stamp
            self.odom_hist.append((stamp, T))
            if self.grid is None:
                self.grid = eg.Grid(floor_z=T_w_b[2, 3])        # base_link 原点在地面
                self.home = pose[:2]
                self.msg = "录制中，可进入自主建图"
        self.integrate_pending()

    def on_imu(self, msg):
        t = msg.header.stamp.to_sec()
        if self.gyro_t is not None and 0 < t - self.gyro_t < 0.1:
            self.gyro_yaw += msg.angular_velocity.z * (t - self.gyro_t)
        self.gyro_t = t
        self.gyro_hist.append((t, self.gyro_yaw))

    def gyro_at(self, t):
        """数据时间 t 时的陀螺仪积分朝向（线性插值）。"""
        h = self.gyro_hist
        if not h or t >= h[-1][0]:
            return self.gyro_yaw
        for k in range(len(h) - 1, 0, -1):
            if h[k - 1][0] <= t:
                (t0, y0), (t1, y1) = h[k - 1], h[k]
                return y0 + (y1 - y0) * (t - t0) / max(t1 - t0, 1e-6)
        return h[0][1]

    def check_yaw(self, now, pose):
        """按位姿的数据时间记录朝向历史（陀螺仪取同一时刻的值）；
        返回 (FAST-LIVO2 与陀螺仪在 YAW_CHECK_WIN 内的朝向变化差, SPIN_WIN 内陀螺仪转过的总角度, 位移)。"""
        now = self.pose_stamp
        if self.yaw_hist and now <= self.yaw_hist[-1][0]:
            return 0.0, 0.0, 0.0       # 没有新位姿
        y = pose[2]
        self.livo_yaw = y if self.livo_yaw is None else self.livo_yaw + wrap(y - self.livo_yaw)
        h = self.yaw_hist
        h.append((now, self.livo_yaw, self.gyro_at(now), pose[0], pose[1]))
        while h and now - h[0][0] > SPIN_WIN:
            h.popleft()
        old = next((e for e in h if now - e[0] <= YAW_CHECK_WIN), h[0])
        diff = abs((self.livo_yaw - old[1]) - (self.gyro_yaw - old[2])) if now - old[0] > YAW_CHECK_WIN * 0.8 else 0.0
        turned = sum(abs(b[2] - a[2]) for a, b in zip(h, list(h)[1:]))
        moved = math.hypot(pose[0] - h[0][3], pose[1] - h[0][4])
        return diff, turned if now - h[0][0] > SPIN_WIN * 0.8 else 0.0, moved

    def on_cloud(self, msg):
        self.scan_n += 1
        if self.scan_n % SCAN_EVERY:
            return
        off = {f.name: f.offset for f in msg.fields}
        a = np.frombuffer(msg.data, dtype=np.dtype({
            "names": ["x", "y", "z"], "formats": ["<f4"] * 3,
            "offsets": [off["x"], off["y"], off["z"]], "itemsize": msg.point_step}), count=msg.width * msg.height)
        xyz = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(np.float64)
        xyz = xyz[np.einsum("ij,ij->i", xyz, xyz) > 0.04][::3]     # 去掉无效点，3 抽 1
        base = xyz @ self.T_b_l[:3, :3].T + self.T_b_l[:3, 3]
        xyz = xyz[~self.safety.is_self(base[:, :2])]
        with self.integ_lock:
            self.cloud_q.append((msg.header.stamp.to_sec(), xyz))
        self.integrate_pending()

    def integrate_pending(self):
        """把排队的点云与同一帧的 FAST-LIVO2 位姿配对后写进栅格（位姿时间为该帧末尾，约晚 0.1 s）。
        FAST-LIVO2 处理落后时点云先排队，等位姿到了再用；不能用"最新位姿"凑合，否则栅格会被抹花。"""
        with self.integ_lock:
            if self.grid is None or not self.odom_hist:
                return
            done = []
            for ts, xyz in self.cloud_q:
                best = min(self.odom_hist, key=lambda o: abs(o[0] - (ts + 0.1)))
                if abs(best[0] - (ts + 0.1)) < 0.06:
                    T = best[1]
                    pl = xyz + self.t_i_l                           # 雷达系 → IMU 系
                    w = pl @ T[:3, :3].T + T[:3, 3]
                    self.grid.integrate(T[:3, :3] @ self.t_i_l + T[:3, 3], w)
                    if self.COLLECT_CLOUD:
                        near = np.einsum("ij,ij->i", xyz, xyz) < eg.CLOUD_RANGE ** 2
                        with self.cloud_lock:
                            self.cloud_batches.append(eg.voxel_keys(w[near]))
                    self.grid.mark_free_disk((T @ self.T_i_b)[:2, 3])
                    done.append(ts)
                elif ts + 0.1 < self.odom_hist[-1][0] - 0.5:
                    done.append(ts)                                 # 等不到对应位姿（FAST-LIVO2 丢帧），放弃
            self.cloud_q = deque(((t, x) for t, x in self.cloud_q if t not in done), maxlen=20)

    # ------------------------------------------------------------ 进入 / 退出 / 取消停止（网页调用）
    def enable(self, strategy=None):
        if strategy is not None and strategy not in eg.STRATEGIES:
            return False, f"未知策略 {strategy}"
        with self.lock:
            if self.pose is None:
                return False, "FAST-LIVO2 还没输出位姿，请稍候"
            if self.enabled:
                return False, "已在自主建图中"
            if strategy:
                self.strategy = strategy
            self.region, self.region_switches = eg.region_of(self.pose[:2]), 0
            self.enabled, self.stop_at, self.going_home = True, None, False
            self.goal, self.path, self.corners, self.blacklist, self.visited = None, [], [], [], []
            self.corner_idx = []
            self.feedback = {}      # 清掉进入前的反馈：里面的 others 记着刚才的人工遥控，会被误判为又一次接管
            self.t_enter = time.time()
            self.state = "explore" if self.spun else "spin"
            self.msg = "开始探索" if self.spun else "原地转一圈，先看清四周"
        rospy.loginfo("进入自主建图，策略 %s", self.strategy)
        return True, f"已进入自主建图（{eg.STRATEGIES[self.strategy]}）"

    def disable(self, why="已退出自主建图", stop_robot=True):
        with self.lock:
            if not self.enabled:
                return False, "未在自主建图中"
            was = self.enabled
            self.enabled = False
            self.goal, self.path, self.corners = None, [], []
            self.doors, self.mode, self.slim_doors, self.narrow = [], "", set(), False
            if self.state != "error":
                self.state, self.msg = "idle", why
        if was and stop_robot:
            self.send(0, 0, 0)
        rospy.loginfo(why)
        return True, why

    def cancel_stop(self):
        with self.lock:
            if self.stop_at is None:
                return False, "没有在倒计时"
            self.stop_at, self.state, self.msg = None, "idle", "已取消自动停止，录制继续"
        return True, self.msg

    # ------------------------------------------------------------ 禁行线（网页调用）
    def load_fences(self):
        try:
            with open(self.fence_file) as f:
                self.fences = [{"id": int(d["id"]), "a": [float(v) for v in d["a"][:2]], "b": [float(v) for v in d["b"][:2]]}
                               for d in json.load(f)["fences"]]
        except (OSError, TypeError, ValueError, KeyError):
            self.fences = []

    def save_fences(self):
        if not self.fence_file:
            return
        tmp = self.fence_file + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"fences": self.fences}, f)
        os.replace(tmp, self.fence_file)

    def add_fence(self, a, b):
        a, b = [round(float(v), 3) for v in a[:2]], [round(float(v), 3) for v in b[:2]]
        if not all(math.isfinite(v) for v in a + b):
            return False, "坐标无效"
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        if length < 0.2:
            return False, "线太短（不到 0.2 m），没有添加"
        with self.lock:
            fid = max([f["id"] for f in self.fences], default=0) + 1
            self.fences = self.fences + [{"id": fid, "a": a, "b": b}]
            self.save_fences()
        rospy.loginfo("添加禁行线 %d：(%.2f, %.2f) – (%.2f, %.2f)，长 %.1f m", fid, a[0], a[1], b[0], b[1], length)
        return True, f"已添加禁行线 {fid}（长 {length:.1f} m）"

    def del_fence(self, fid):
        with self.lock:
            n = len(self.fences)
            self.fences = [f for f in self.fences if f["id"] != int(fid)]
            if len(self.fences) == n:
                return False, "没有这条禁行线"
            self.save_fences()
        return True, f"已删除禁行线 {int(fid)}"

    def clear_fences(self):
        with self.lock:
            n, self.fences = len(self.fences), []
            self.save_fences()
        return True, f"已清空 {n} 条禁行线"

    def fence_cells(self, local):
        """禁行线 → 局部格坐标的线段，给 explore_grid.apply_fences。"""
        return [(local(f["a"]), local(f["b"])) for f in self.fences]

    def fail(self, why):
        """调用方需持有 self.lock。"""
        self.enabled, self.goal, self.path, self.corners = False, None, [], []
        self.state, self.msg = "error", why
        rospy.logerr(why)

    # ------------------------------------------------------------ 规划（后台线程）
    def plan_loop(self):
        while not rospy.is_shutdown():
            t0 = time.time()
            try:
                self.replan()
            except Exception as e:      # noqa: BLE001
                rospy.logerr("规划异常：%s", e)
            time.sleep(max(0.0, REPLAN - (time.time() - t0)))

    def replan(self):
        with self.lock:
            grid, pose, state, enabled = self.grid, self.pose, self.state, self.enabled
        if grid is None:
            return
        st, (i0, j0) = grid.state()
        if st is None:
            return
        sub = grid.sub()
        self.grid_png = eg.render(st)
        h, w = st.shape
        self.grid_meta = {"x0": (i0 - grid.n / 2) * eg.RES, "y0": (j0 - grid.n / 2) * eg.RES,
                          "w": h * eg.RES, "h": w * eg.RES}
        local = lambda xy: tuple(grid.cell(xy) - (i0, j0))
        to_world = lambda ij: tuple(np.round(grid.center(np.asarray(ij) + (i0, j0)), 3).tolist())
        with self.lock:
            bl = [local(b) for b in self.blacklist + self.visited]
            keep_goal = local(self.goal) if self.goal and enabled else None
            keep_path = [local(c) for c in self.corners] if self.corners and enabled else None
            strategy, region = self.strategy, self.region
            keep_doors = [(local(e), local(x)) for e, x in self.doors] if enabled else []
            fences = self.fence_cells(local)
        st = eg.apply_fences(st, fences, keep=local(pose[:2]))      # 禁行线当墙（栅格图 grid_png 不带，网页另画）
        res = eg.plan(st, local(pose[:2]), bl, local(self.home) if self.going_home else None, keep_goal, keep_path,
                      strategy=strategy, heading=pose[2], region=region, origin=tuple(grid.center((i0, j0))),
                      keep_doors=keep_doors, sub=sub)
        with self.lock:
            self.frontiers = [(to_world(c), n) for c, n in res.get("frontiers", [])]
            if not enabled or state not in ("explore", "home") or not self.enabled:
                return
            if "path" in res:
                goal = to_world(res["goal"])
                if self.goal is not None and goal != self.goal and not self.going_home:
                    self.goals_done += 1        # 原目标附近的边界在路上已经看清，换下一个
                if not self.going_home and "region" in res and res["region"] != self.region:
                    self.region = res["region"]
                    self.region_switches += 1
                self.corners = [to_world(c) for c in res["path"]]
                self.path, self.corner_idx = densify(self.corners)
                if "doors" in res:      # 沿用原路线时没有这一项：门不变
                    self.doors = [(to_world(e), to_world(x)) for e, x in res["doors"]]
                    self.slim_doors = {d[1] for d, s in zip(self.doors, res.get("doors_slim", [])) if s}
                self.goal = goal
                self.msg = (f"前往{self.HOME_LABEL}，剩余 {res['length']:.1f} m" if self.going_home
                            else f"{eg.STRATEGIES[self.strategy]}：前往第 {self.goals_done + 1} 个边界，"
                                 f"路程 {res['length']:.1f} m，剩余边界 {len(self.frontiers)} 处")
            elif self.going_home:
                self.fail(f"无法规划到{self.HOME_LABEL}：{res.get('reason')}")
            else:
                self.going_home, self.path, self.goal = True, [], None
                self.state, self.msg = "home", f"{res.get('reason')}，返回起点"

    # ------------------------------------------------------------ 控制（主线程 10 Hz）
    def send(self, vx, vy, wz):
        self.cmd = (round(vx, 3), round(vy, 3), round(wz, 3))
        if DRY_RUN:
            self.feedback = {"ok": True}
            return True
        body = json.dumps({"vx": vx, "vy": vy, "wz": wz, "safe": True, "source": "explore",
                           "narrow": self.narrow}).encode()
        req = urllib.request.Request(TELEOP, data=body, method="POST", headers={"Content-Type": "application/json"})
        t0 = time.perf_counter()
        try:
            with urllib.request.urlopen(req, timeout=0.3) as r:
                self.feedback = json.loads(r.read())
        except urllib.error.HTTPError as e:
            self.feedback = json.loads(e.read() or b"{}")
        except OSError as e:
            self.timeouts += 1
            self.feedback = {"ok": False, "msg": f"7011 遥控服务无响应：{e}"}
            if time.time() - self.last_timeout_log > 5:
                self.last_timeout_log = time.time()
                rospy.logwarn("向 7011 发指令失败（累计 %d 次）：%s", self.timeouts, e)
        self.lat.append((time.perf_counter() - t0) * 1000)
        return self.feedback.get("ok", False)

    def active_door(self, pose):
        """机器人此刻是否在某扇门的"门前预备点 → 门后预备点"这一段上。
        返回 (沿轴线走了多远, 偏离中线多少（左为正）, 段长, 轴线朝向, 轴线单位向量, 是否窄门) 或 None。"""
        x, y, _ = pose
        for e, xo in self.doors:
            if xo not in self.corners:          # 门后预备点已经过了（或路线换了）
                continue
            dx, dy = xo[0] - e[0], xo[1] - e[1]
            L = math.hypot(dx, dy)
            if L < 1e-3:
                continue
            ux, uy = dx / L, dy / L
            s_ = (x - e[0]) * ux + (y - e[1]) * uy
            lat = -(x - e[0]) * uy + (y - e[1]) * ux
            if -DOOR_ENTER <= s_ <= L - 0.05 and abs(lat) <= (0.6 if s_ < DOOR_ENTER + 0.2 else 0.45):
                return s_, lat, L, math.atan2(uy, ux), (ux, uy), xo in self.slim_doors
        return None

    def follow(self, pose):
        """跟随路线：返回 (vx, vy, wz) 或 None（已到达）。
        平时车头朝前进方向走（看着自然，相机画面也稳）：偏离大时先原地转向，偏离小时边走边转。
        转向被避障限制（旁边有障碍，见 web/safety.py：中心离障碍 0.56 m 以内减速、0.39 m 以内禁止）时不在原地干等：
        利用全向底盘沿路线平移（车头不必朝前，倒着也行），同时按避障允许的速度继续转，到宽敞处自然转过来。
        死胡同、贴着障碍的拐弯都靠这个出来。
        过门：在门前预备点（宽敞处）把车头对正门的轴线，然后沿轴线直线穿过，偏离中线用横移修正、不转车头。"""
        x, y, yaw = pose
        if self.goal is None:
            return 0.0, 0.0, 0.0
        # 先判到达：已在目标处时路径只有一个点
        if math.hypot(self.goal[0] - x, self.goal[1] - y) < ARRIVE:
            self.mode = ""
            return None
        if len(self.path) < 2:
            return 0.0, 0.0, 0.0
        lim = self.feedback.get("limit") or {}
        rot_scale = lim.get("rot_scale", 1.0) if abs(self.cmd[2]) > 0.05 else None     # 上一拍没发转向就不知道
        now = time.time()
        if math.hypot(self.cmd[0], self.cmd[1]) > 0.02 and lim.get("lin_scale", 1.0) == 0:
            self.lin_block_t0 = self.lin_block_t0 or now
            if now - self.lin_block_t0 > TIGHT_AFTER:
                self.tight_until = now + TIGHT_TIME
        else:
            self.lin_block_t0 = None
        tight = now < self.tight_until

        door = self.active_door(pose)
        self.narrow = False
        if door is None:
            self.door_t0, self.door_skip, self.slim_refuse_t0 = None, False, None
            self.slim_hist.clear()
            self.slim_lat = self.slim_width = None
        else:
            s_, lat, L, ayaw, (ux, uy), slim = door
            align, lat_tol = (SLIM_ALIGN, SLIM_LAT_TOL) if slim else (DOOR_ALIGN, DOOR_LAT_TOL)
            err = wrap(ayaw - yaw)
            if slim and abs(err) < 2 * SLIM_ALIGN:        # 车头大致对正以后，按实际看到的两侧障碍对中
                if now - self.slim_scan_t > SLIM_SCAN_PERIOD:
                    so = side_offset(scan_points(), err, min(2.8, L - s_ + 0.3))
                    self.slim_scan_t = now
                    self.slim_hist.append(so)
                    ok = [h for h in self.slim_hist if h is not None]
                    wd = [h[1] for h in ok if h[1] is not None]
                    self.slim_lat = float(np.median([h[0] for h in ok])) if len(ok) >= 2 else None
                    self.slim_width = float(np.median(wd)) if len(wd) >= 3 else None
                if self.slim_lat is not None:
                    lat = self.slim_lat
                too_narrow = self.slim_width is not None and self.slim_width < SLIM_LIVE_MIN
                self.slim_refuse_t0 = (self.slim_refuse_t0 or now) if too_narrow else None
            else:
                too_narrow, self.slim_refuse_t0 = False, None
            lat_max = SLIM_LAT_MAX if slim else DOOR_LAT_MAX
            side = -max(-lat_max, min(lat_max, DOOR_LAT_GAIN * lat))      # 朝中线横移（世界系里沿门的左法向）
            c_, s2 = math.cos(yaw), math.sin(yaw)

            def body(fwd):          # 沿轴线 fwd、朝中线 side → 底盘系速度
                wx, wy = fwd * ux - side * uy, fwd * uy + side * ux
                return c_ * wx + s2 * wy, -s2 * wx + c_ * wy

            if abs(err) > align and not self.door_skip and s_ < DOOR_ENTER + 0.2:
                if self.door_t0 is None:
                    self.door_t0 = now
                # 窄门不对正就不进：一直转不动的话停在这里，由"卡住"的处理去退开、换目标
                if not slim and now - self.door_t0 > DOOR_ALIGN_WAIT and rot_scale is not None and rot_scale < ROT_BLOCKED:
                    self.door_skip = True       # 预备点处也转不动：不对了
                else:
                    # 门前（宽敞处）：原地把车头对正门的轴线，同时横移到中线上；不往前
                    self.mode, self.turning = "door_align", False
                    bx, by = body(0.0)
                    return bx, by, math.copysign(min(W_MAX, max(MIN_TURN_W, TURN_GAIN * abs(err))), err)
            self.mode, self.turning = "door", False
            self.narrow = slim
            v = min(V_MAX, SLIM_V if slim else DOOR_V)
            if s_ >= 0 or slim:                 # 已到门前预备点：偏离中线多就先别往前，对中了再走
                v *= max(0.0, 1.0 - abs(lat) / lat_tol)
            if too_narrow:
                v = 0.0                         # 实时量出来不够宽：不往前
            bx, by = body(v)
            w_max = SLIM_W_MAX if slim else DOOR_W_MAX
            wz = 0.0 if self.door_skip else max(-w_max, min(w_max, DOOR_YAW_GAIN * err))
            return bx, by, wz

        pts = np.array(self.path)
        d = np.hypot(pts[:, 0] - x, pts[:, 1] - y)
        i = int(np.argmin(d))
        ahead = np.cumsum(np.r_[0, np.hypot(*np.diff(pts[i:], axis=0).T)])
        k = i + int(np.searchsorted(ahead, TIGHT_LOOKAHEAD if tight else LOOKAHEAD))
        # 前视点不越过下一个拐点（离拐点还远时就瞄准拐点），否则会从弯道内侧切过去贴上障碍
        nxt = next((c for c in self.corner_idx if c > i), None)
        if nxt is not None:
            vtx = (float(pts[nxt][0]), float(pts[nxt][1]))
            if math.hypot(vtx[0] - x, vtx[1] - y) <= CORNER_SNAP:
                self.corner_passed = vtx        # 到过跟前就算过了：之后即使离它又远了一点也不再回头瞄它（否则车头来回转）
            elif k > nxt and self.corner_passed != vtx:
                k = nxt
        tx, ty = pts[min(k, len(pts) - 1)]
        dx, dy = tx - x, ty - y
        bx = math.cos(yaw) * dx + math.sin(yaw) * dy                # 前视点在底盘系
        by = -math.sin(yaw) * dx + math.cos(yaw) * dy
        alpha = math.atan2(by, bx)
        wz = max(-W_MAX, min(W_MAX, TURN_GAIN * alpha))
        dist = math.hypot(self.goal[0] - x, self.goal[1] - y)
        v = V_MAX * max(0.3, min(1.0, dist / (2.5 * V_MAX)))    # 接近目标时减速
        n = math.hypot(bx, by) or 1.0
        if abs(alpha) > TURN_IN:
            self.turning = True
        elif abs(alpha) < TURN_OUT:
            self.turning = False
        if tight:
            # 刚被停死过：贴着规划的路线平移（短前视、车头不必朝前），同时把车头慢慢转向前进方向
            self.mode = "shift"
            v = min(v, SHIFT_V)
            return v * bx / n, v * by / n, (math.copysign(max(MIN_TURN_W, abs(wz)), alpha) if abs(alpha) > TURN_OUT else wz)
        if self.turning:
            w_turn = math.copysign(max(MIN_TURN_W, abs(wz)), alpha)
            if rot_scale is None or rot_scale >= ROT_FREE:
                self.mode = "turn"
                return 0.0, 0.0, w_turn
            self.mode = "shift"                 # 转向受限：平移着沿路线走，边走边转
            v = min(v, SHIFT_V)
            return v * bx / n, v * by / n, w_turn
        self.mode = ""
        v *= math.cos(alpha)            # 15°~45° 之间边转边减速
        return v * bx / n, v * by / n, wz

    def run(self):
        rate = rospy.Rate(10)
        spun, last_yaw = 0.0, None
        trail = deque(maxlen=40)    # 最近走过的位置（每 5 cm 记一个，约 2 m）：卡住后沿来路退回
        progress = []               # [(时间, x, y)]
        blocked_since = None
        backoff_until, backoff_v = 0.0, (0.0, 0.0)
        while not rospy.is_shutdown():
            rate.sleep()
            now = time.time()
            if self.auto_start and self.pose is not None:
                self.auto_start = False
                self.enable()
            with self.lock:
                pose, pose_t, state, enabled, stop_at = self.pose, self.pose_t, self.state, self.enabled, self.stop_at
            if stop_at is not None and now >= stop_at:
                self.stop_recording()
                continue
            if not enabled:
                spun, last_yaw = 0.0, None
                trail.clear()
                progress.clear()
                blocked_since, backoff_until = None, 0.0
                self.yaw_hist.clear()
                self.spins = 0
                continue
            if self.gyro_t is not None:
                diff, turned, moved = self.check_yaw(now, pose)
                if diff > YAW_MAX_DIFF:
                    self.send(0, 0, 0)
                    with self.lock:
                        self.fail(f"FAST-LIVO2 朝向与陀螺仪不一致（{YAW_CHECK_WIN:.0f} s 内相差 {math.degrees(diff):.0f}°），"
                                  "疑似定位跑飞，已退出自主建图（录制继续）")
                    continue
                if turned > SPIN_ANGLE and moved < SPIN_DIST and state != "spin":
                    self.spins += 1
                    self.yaw_hist.clear()
                    if self.spins >= SPIN_MAX:
                        self.send(0, 0, 0)
                        with self.lock:
                            self.fail(f"反复原地打转（{self.spins} 次），已退出自主建图（录制继续）")
                        continue
                    with self.lock:
                        if self.goal is not None and not self.going_home:
                            self.blacklist.append(self.goal)
                        self.goal, self.path, self.corners = None, [], []
                        self.msg = f"原地打转（{SPIN_WIN:.0f} s 内转了 {math.degrees(turned):.0f}°），停下并换目标"
                    rospy.logwarn(self.msg)
                    self.send(0, 0, 0)
                    backoff_until, backoff_v = now + 1.0, (0.0, 0.0)
                    continue
            if now - pose_t > POSE_STALE:
                self.msg = "FAST-LIVO2 位姿中断，暂停"
                continue                # 不再发指令，7011 心跳超时自行减速停车
            lag = now - self.pose_stamp
            if lag > MAX_POSE_LAG:
                self.msg = f"FAST-LIVO2 处理落后 {lag:.1f} s，暂停等它追上"
                if lag < 30:            # 数据时间与本机时间对不上（旧版 FAST-LIVO2）时不暂停
                    continue
            if (self.feedback.get("others") or {}).get("web", math.inf) < TAKEOVER:
                self.disable("人工接管（7011 有人在遥控），已退出自主建图", stop_robot=False)
                continue
            if self.feedback.get("estop"):
                self.msg = "急停中：解除后继续自主建图"
                self.send(0, 0, 0)
                continue
            if now - self.t_enter > TIME_LIMIT and not self.going_home:
                with self.lock:
                    self.going_home, self.state, self.goal, self.path, self.corners = True, "home", None, [], []
                    self.msg = f"达到时长上限 {TIME_LIMIT / 60:.0f} 分钟，返回起点"

            if state == "spin":
                if last_yaw is not None:
                    spun += abs(wrap(pose[2] - last_yaw))
                last_yaw = pose[2]
                if spun >= 2 * math.pi or now - self.t_enter > 2 * math.pi / W_MAX * 2.5:
                    self.send(0, 0, 0)
                    with self.lock:
                        self.spun = True
                        if self.enabled:
                            self.state, self.msg = "explore", "开始探索"
                else:
                    self.send(0, 0, W_MAX)
                continue

            if now < backoff_until:
                self.send(*backoff_v, 0.0)
                continue

            if not trail or math.hypot(pose[0] - trail[-1][0], pose[1] - trail[-1][1]) > 0.05:
                trail.append((pose[0], pose[1]))
            cmd = self.follow(pose)
            if cmd is None:             # 到达
                progress.clear()
                blocked_since = None
                self.send(0, 0, 0)
                if self.going_home:
                    self.finish()
                    continue
                with self.lock:
                    self.goals_done += 1
                    self.visited.append(self.goal)     # 到了还看不清的边界不再来；看清了的边界本来就会消失
                    self.goal, self.path, self.corners = None, [], []
                continue
            self.send(*cmd)
            self.log_ctrl(now, pose)

            # 卡住检测：被避障挡住，或长时间几乎没动
            moving_cmd = math.hypot(cmd[0], cmd[1]) > 0.02
            lim = self.feedback.get("limit") or {}
            if not moving_cmd:
                progress.clear()        # 原地转向（掉头、门前对正）本来就不走：不计入"几乎没动"，否则转完刚起步就被判卡住
            if moving_cmd and lim.get("lin_scale", 1) == 0:
                blocked_since = blocked_since or now
            else:
                blocked_since = None
            progress.append((now, pose[0], pose[1]))
            while progress and now - progress[0][0] > STUCK_TIME:
                progress.pop(0)
            stalled = (moving_cmd and progress and now - progress[0][0] > STUCK_TIME - 0.5
                       and math.hypot(pose[0] - progress[0][1], pose[1] - progress[0][2]) < STUCK_DIST)
            refused = self.slim_refuse_t0 is not None and now - self.slim_refuse_t0 > SLIM_REFUSE_WAIT
            if (blocked_since and now - blocked_since > BLOCKED_TIME) or stalled or refused:
                why = (f"窄门实测净宽 {self.slim_width:.2f} m，不到 {SLIM_LIVE_MIN} m" if refused
                       else "一直被避障挡住" if blocked_since else f"{STUCK_TIME:.0f} s 内几乎没动")
                self.slim_refuse_t0 = None
                if lim.get("reason") and not refused:
                    why += f"：{lim['reason']}"
                n = math.hypot(cmd[0], cmd[1]) or 1.0
                # 沿来路退回约 0.4 m：来的路上是走得通的。原来是"朝远离最近障碍的方向退"，在门口、窄道里
                # 最近的障碍是侧面的墙，那样只会往另一侧墙上挪，退不出来
                back = next((q for q in reversed(trail) if math.hypot(pose[0] - q[0], pose[1] - q[1]) > 0.4), None)
                if back is not None:
                    dx, dy = back[0] - pose[0], back[1] - pose[1]
                    dn = math.hypot(dx, dy)
                    c_, s_ = math.cos(pose[2]), math.sin(pose[2])
                    backoff_v = (BACKOFF_V * (c_ * dx + s_ * dy) / dn, BACKOFF_V * (-s_ * dx + c_ * dy) / dn)
                    trail.clear()
                else:
                    backoff_v = away_from_obstacle(BACKOFF_V) or (-BACKOFF_V * cmd[0] / n, -BACKOFF_V * cmd[1] / n)
                backoff_until = now + BACKOFF_TIME
                self.tight_until = now + BACKOFF_TIME + 2 * TIGHT_TIME      # 退开后再试时贴着路线走，不再走弦
                with self.lock:
                    if self.goal is not None and not self.going_home:
                        self.blacklist.append(self.goal)
                    self.goal, self.path, self.corners = None, [], []
                    self.msg = f"卡住（{why}），后退并换目标"
                rospy.logwarn(self.msg)
                progress.clear()
                blocked_since = None

    def log_ctrl(self, now, pose):
        """每 CTRL_LOG_PERIOD 记一行控制状态（位姿、目标、跟随方式、指令、实际下发、避障限制及其来源）到
        <录制目录>/explore_ctrl.jsonl（导航时是 run/nav_logs/nav_ctrl.jsonl）。事后分析"为什么停在这"用：
        超声波读数不在 raw.bag 里，避障是雷达还是超声波触发的只有这里有。"""
        if now - self.ctrl_t < CTRL_LOG_PERIOD:
            return
        self.ctrl_t = now
        try:
            if self.ctrl_file is None:
                d = self.session or str(PROJECT_DIR / "run" / "nav_logs")
                if not os.path.isdir(d):
                    self.ctrl_file = False
                    return
                self.ctrl_file = open(os.path.join(d, "explore_ctrl.jsonl" if self.session else "nav_ctrl.jsonl"), "a")
            if self.ctrl_file:
                lim = self.feedback.get("limit") or {}
                self.ctrl_file.write(json.dumps({
                    "t": round(now, 2), "pose": [round(v, 3) for v in pose], "state": self.state, "mode": self.mode,
                    "narrow": self.narrow, "slim_width": self.slim_width if self.narrow or self.mode == "door_align" else None,
                    "goal": self.goal, "cmd": list(self.cmd), "applied": self.feedback.get("applied"),
                    "limit": lim, "msg": self.msg}, ensure_ascii=False) + "\n")
                self.ctrl_file.flush()
        except (OSError, TypeError, ValueError):
            self.ctrl_file = False

    def finish(self):
        """回到起点：退出自主建图，开始停止录制的倒计时。"""
        with self.lock:
            self.enabled, self.going_home = False, False
            self.state = "countdown"
            self.stop_at = time.time() + STOP_COUNTDOWN
            self.msg = f"自主建图完成，已回到起点；{STOP_COUNTDOWN // 60} 分钟内不取消将自动停止录制"
        rospy.loginfo(self.msg)
        self.save_result()

    def stop_recording(self):
        with self.lock:
            self.stop_at, self.state, self.msg = None, "idle", "倒计时结束，正在停止录制"
        self.save_result()
        # record.sh stop 会停掉本进程，所以放到独立会话里跑
        subprocess.Popen([str(PROJECT_DIR / "record.sh"), "stop"], start_new_session=True,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)

    def save_result(self):
        if not self.session:
            return
        with open(os.path.join(self.session, "explore.json"), "w") as f:
            json.dump(self.snapshot(full=True), f, ensure_ascii=False)
        if self.grid_png:
            with open(os.path.join(self.session, "explore_grid.png"), "wb") as f:
                f.write(self.grid_png)
        self.save_grid()

    def merge_cloud(self):
        with self.cloud_lock:
            batches, self.cloud_batches = self.cloud_batches, []
        if batches:
            k, c = eg.merge_counts(self.cloud_keys, self.cloud_counts, np.concatenate(batches))
            with self.cloud_lock:
                self.cloud_keys, self.cloud_counts = k, c

    def cloud_loop(self):
        while not rospy.is_shutdown():
            time.sleep(10)
            try:
                self.merge_cloud()
            except Exception as e:      # noqa: BLE001
                rospy.logerr("点云合并异常：%s", e)

    def save_grid(self):
        """栅格计数存为 explore_grid.npz（裁到已观测区域）、3D 点云体素计数存为 explore_cloud.npz，
        生成导航地图（scripts/nav_map.py）直接用，不必重读 raw.bag。"""
        self.merge_cloud()
        if self.session and len(self.cloud_keys):
            tmp = os.path.join(self.session, "explore_cloud.tmp.npz")
            np.savez_compressed(tmp, keys=self.cloud_keys, counts=self.cloud_counts, voxel=eg.CLOUD_VOXEL)
            os.replace(tmp, os.path.join(self.session, "explore_cloud.npz"))
        grid = self.grid
        if grid is None or grid.bbox is None:
            return
        i0, i1, j0, j1 = grid.bbox
        tmp = os.path.join(self.session, "explore_grid.tmp.npz")
        np.savez_compressed(tmp, hits=grid.hits[i0:i1, j0:j1], free=grid.free[i0:i1, j0:j1], i0=i0, j0=j0,
                            off=grid.pack_off(i0, i1, j0, j1),
                            n=grid.n, res=eg.RES, floor_z=grid.floor_z)
        os.replace(tmp, os.path.join(self.session, "explore_grid.npz"))

    def snapshot(self, full=False):
        with self.lock:
            return {
                "state": self.state, "msg": self.msg, "enabled": self.enabled,
                "elapsed_s": round(time.time() - self.t_enter) if self.enabled else None,
                "stop_in": max(0, round(self.stop_at - time.time())) if self.stop_at else None,
                "goals_done": self.goals_done, "strategy": self.strategy, "strategies": eg.STRATEGIES,
                "region": self.region, "region_switches": self.region_switches, "pose": self.pose and [round(v, 3) for v in self.pose],
                "home": self.home and [round(v, 3) for v in self.home], "goal": self.goal,
                "path": self.corners, "frontiers": self.frontiers,
                "blacklist": self.blacklist, "visited": self.visited, "grid": self.grid_meta, "cmd": self.cmd,
                "applied": self.feedback.get("applied"),
                "mode": self.mode if self.enabled else "", "doors": [[list(e), list(x)] for e, x in self.doors] if self.enabled else [],
                "limit": (self.feedback.get("limit") or {}) if self.enabled else {},
                "fences": self.fences,
                "limit_reason": (self.feedback.get("limit") or {}).get("reason") if self.enabled else "",
                "teleop_msg": self.feedback.get("msg") if self.enabled and not self.feedback.get("ok", True) else "",
                "v_max": V_MAX, "time_limit_min": TIME_LIMIT / 60, "dry_run": DRY_RUN,
                "cmd_ms_p90": round(sorted(self.lat)[int(len(self.lat) * 0.9)], 1) if self.lat else None,
                "pose_lag": round(time.time() - self.pose_stamp, 2) if self.pose_stamp else None,
                "cmd_timeouts": self.timeouts,
            }


def serve(ex):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, body, ctype="application/json; charset=utf-8", code=200):
            if isinstance(body, dict):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path.startswith("/state"):
                self.reply(ex.snapshot())
            elif self.path.startswith("/grid.png") and ex.grid_png:
                self.reply(ex.grid_png, "image/png")
            else:
                self.send_error(404)

        def do_POST(self):
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}") if n else {}
            except ValueError:
                body = {}
            if not isinstance(body, dict):
                body = {}
            try:
                if self.path == "/enable":
                    ok, msg = ex.enable(body.get("strategy"))
                elif self.path == "/disable":
                    ok, msg = ex.disable()
                elif self.path == "/cancel":
                    ok, msg = ex.cancel_stop()
                elif self.path == "/fence":
                    ok, msg = ex.add_fence(body["a"], body["b"])
                elif self.path == "/fence/delete":
                    ok, msg = ex.del_fence(body["id"])
                elif self.path == "/fence/clear":
                    ok, msg = ex.clear_fences()
                else:
                    return self.send_error(404)
            except (KeyError, TypeError, ValueError, IndexError) as e:
                ok, msg = False, f"参数错误：{e}"
            self.reply({"ok": ok, "msg": msg}, code=200 if ok else 409)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()


def main():
    rospy.init_node("explorer")
    ex = Explorer()
    rospy.Subscriber("/aft_mapped_to_init", Odometry, ex.on_odom, queue_size=10)
    rospy.Subscriber("/livox/lidar", PointCloud2, ex.on_cloud, queue_size=1, buff_size=2 ** 24)
    rospy.Subscriber("/livox/imu", Imu, ex.on_imu, queue_size=400)
    serve(ex)
    threading.Thread(target=ex.plan_loop, daemon=True).start()
    threading.Thread(target=ex.cloud_loop, daemon=True).start()
    rospy.loginfo("explorer 启动：限速 %.2f m/s %.2f rad/s，每次时长上限 %.0f 分钟，默认策略 %s%s", V_MAX, W_MAX,
                  TIME_LIMIT / 60, ex.strategy, "（只算不动）" if DRY_RUN else "")
    try:
        ex.run()
    finally:
        if ex.enabled:
            ex.send(0, 0, 0)
        ex.save_result()


if __name__ == "__main__":
    main()
