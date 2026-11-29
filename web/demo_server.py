#!/usr/bin/env python3
"""示范录制网页（端口 7015）：人开着机器人过门、转弯，把过程中的遥控指令、超声波、避障用的雷达点和避障的判断记下来，
用来分析"人是怎么走的、传感器当时是什么样"，给自主过门定参数。

底盘、相机、雷达点、超声波都由 7011（teleop_server.py）提供，本服务只是转发 + 记录，自己不碰 SDK：
    GET  /                    页面（web/demo.html，单文件，不用构建）
    GET  /api/scan | /api/status | /api/camera/<名称>.jpg     转发 7011
    POST /api/cmd             {"vx", "vy", "wz", "safe"} 转发 7011（source=demo），同时记下来
    POST /api/stop | /api/release   急停 / 解除，转发 7011
    GET  /api/demo            示范状态 + 历史示范列表
    POST /api/demo/start      {"name", "record"} 开始示范。record=true（默认）时同时 record.sh start：
                              有 raw.bag（原始点云、6 路相机）和 FAST-LIVO2 位姿，示范记录写在该录制目录里
    POST /api/demo/stop       结束示范（同时停止它启动的录制）
    POST /api/demo/mark       {"text"} 在记录里打一个标记（"到门口了"、"这里蹭了一下"）

记录 <目录>/demo.jsonl，每 0.1 s 一行：
    t 时间戳、cmd 网页指令 [vx, vy, wz]、safe 避障是否干预、applied 实际下发、odom 底盘里程计、
    us 8 个超声波读数、limit 避障的判断（safe=false 时是"如果开着避障会怎么限"，带 shadow: true）、
    pts 避障用的雷达障碍点（底盘系，每 0.2 s 一次）、mark 标记
<目录>/demo.json：名称、起止时间、行数。目录 = 录制目录，或不同时录制时的 <数据根>/_demos/<时间>。
"""
import json
import os
import re
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from webcommon import DATA_ROOT, PROJECT_DIR, BaseHandler, parse_kv, run_script

PORT = 7015
TELEOP = "http://127.0.0.1:7011"
RECORD = PROJECT_DIR / "record.sh"
PAGE = Path(__file__).resolve().parent / "demo.html"
LOG_RATE = 10               # 记录频率 (Hz)
PTS_EVERY = 2               # 每这么多行带一次雷达点
CAMERA_PATH = re.compile(r"^/api/camera/(\w+)\.jpg$")


def teleop_get(path, timeout=0.5):
    with urllib.request.urlopen(TELEOP + path, timeout=timeout) as r:
        return r.read()


def teleop_post(path, body, timeout=1.0):
    req = urllib.request.Request(TELEOP + path, data=json.dumps(body or {}).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


class Demo:
    def __init__(self):
        self.lock = threading.Lock()
        self.state = "idle"         # idle / starting / running / stopping
        self.msg = ""
        self.name = ""
        self.dir = None
        self.own_record = False     # 录制是不是本次示范启动的（是才由我们停）
        self.t0 = 0.0
        self.rows = 0
        self.file = None
        self.cmd = {"v": [0.0, 0.0, 0.0], "safe": True, "t": 0.0}
        self.marks = []
        threading.Thread(target=self.log_loop, daemon=True).start()

    # ---------------------------------------------------------------- 开始 / 结束
    def start(self, name, record):
        with self.lock:
            if self.state != "idle":
                return False, "示范正在进行或正在启动 / 结束"
            self.state, self.msg, self.name = "starting", "正在启动", name.strip() or "未命名"
        threading.Thread(target=self._start, args=(record,), daemon=True).start()
        return True, ""

    def _start(self, record):
        try:
            st = parse_kv(run_script(RECORD, "status", timeout=10)[1])
            own = False
            if record:
                if st.get("status") == "idle":
                    self.msg = "正在启动录制（约 12 s）"
                    code, out = run_script(RECORD, "start", timeout=120)
                    if code != 0:
                        raise RuntimeError("录制启动失败：" + (out.splitlines()[-1] if out else "未知原因"))
                    own = True
                    st = parse_kv(run_script(RECORD, "status", timeout=10)[1])
                elif st.get("status") != "recording":
                    raise RuntimeError(f"录制正处于 {st.get('status')}，稍后再试")
            if record and st.get("session"):
                d = Path(st["session"])
            else:
                d = DATA_ROOT / "_demos" / time.strftime("%Y%m%d_%H%M%S")
                d.mkdir(parents=True, exist_ok=True)
            f = open(d / "demo.jsonl", "a")
            with self.lock:
                self.dir, self.own_record, self.file = d, own, f
                self.t0, self.rows, self.marks = time.time(), 0, []
                self.state, self.msg = "running", ""
            self._meta()
        except Exception as e:      # noqa: BLE001
            with self.lock:
                self.state, self.msg = "idle", str(e)

    def _meta(self, end=None):
        meta = {"name": self.name, "start": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.t0)),
                "start_t": round(self.t0, 2), "rows": self.rows, "rate_hz": LOG_RATE,
                "with_recording": self.dir is not None and self.dir.parent == DATA_ROOT}
        if end:
            meta.update(end=time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(end)), duration_s=round(end - self.t0, 1))
        with open(self.dir / "demo.json", "w") as f:
            json.dump(meta, f, ensure_ascii=False, indent=1)

    def stop(self):
        with self.lock:
            if self.state != "running":
                return False, "没有正在进行的示范"
            self.state, self.msg = "stopping", "正在保存"
            f, self.file = self.file, None
        f.close()
        self._meta(time.time())
        threading.Thread(target=self._stop, daemon=True).start()
        return True, ""

    def _stop(self):
        msg = ""
        try:
            if self.own_record:
                self.msg = "正在停止录制并保存地图"
                code, out = run_script(RECORD, "stop", timeout=600)
                if code != 0:
                    msg = "停止录制失败：" + (out.splitlines()[-1] if out else "")
        except Exception as e:      # noqa: BLE001
            msg = str(e)
        with self.lock:
            self.state, self.msg = "idle", msg or f"已保存：{self.dir}"

    def mark(self, text):
        with self.lock:
            if self.state != "running":
                return False
            self.marks.append(str(text)[:80])
        return True

    # ---------------------------------------------------------------- 记录
    def log_loop(self):
        n = 0
        while True:
            t = time.time()
            if self.state == "running" and self.file is not None:
                row = {"t": round(t, 3)}
                try:
                    scan = json.loads(teleop_get("/api/scan"))
                    stt = json.loads(teleop_get("/api/status"))
                    with self.lock:
                        c = dict(self.cmd)
                        marks, self.marks = self.marks, []
                    fresh = t - c["t"] < 0.5
                    row.update(cmd=c["v"] if fresh else [0.0, 0.0, 0.0], safe=c["safe"],
                               applied=stt.get("applied"), odom=stt.get("odom"), source=stt.get("source"),
                               estop=stt.get("estop"), us=scan.get("us"), limit=scan.get("limit"),
                               scan_age=scan.get("age"))
                    if n % PTS_EVERY == 0:
                        row["pts"] = scan.get("pts")
                    if marks:
                        row["mark"] = marks
                except (OSError, ValueError) as e:
                    row["error"] = str(e)
                with self.lock:
                    if self.file is not None:
                        self.file.write(json.dumps(row, ensure_ascii=False) + "\n")
                        self.file.flush()
                        self.rows += 1
                n += 1
            time.sleep(max(0.0, 1 / LOG_RATE - (time.time() - t)))

    # ---------------------------------------------------------------- 状态
    def status(self):
        with self.lock:
            st = {"state": self.state, "msg": self.msg, "name": self.name, "rows": self.rows,
                  "dir": str(self.dir) if self.dir else "",
                  "elapsed_s": round(time.time() - self.t0, 1) if self.state == "running" else None}
        return st


def history(limit=30):
    out = []
    roots = list(DATA_ROOT.glob("*/demo.json")) + list((DATA_ROOT / "_demos").glob("*/demo.json"))
    for f in sorted(roots, key=lambda p: p.stat().st_mtime, reverse=True)[:limit]:
        try:
            m = json.loads(f.read_text())
        except (OSError, ValueError):
            continue
        m["dir"] = f.parent.name if f.parent.parent == DATA_ROOT else "_demos/" + f.parent.name
        out.append(m)
    return out


demo = Demo()


class Handler(BaseHandler):
    def do_GET(self):
        path, _, query = self.path.partition("?")
        if path in ("/", "/index.html", "/demo.html"):
            return self.send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        if path == "/api/demo":
            st = demo.status()
            st["record"] = parse_kv(run_script(RECORD, "status", timeout=10)[1]).get("status", "")
            st["history"] = history()
            return self.send(200, st)
        if path in ("/api/scan", "/api/status") or CAMERA_PATH.match(path):
            try:
                body = teleop_get(path + ("?" + query if query else ""), timeout=2)
            except urllib.error.HTTPError as e:
                return self.send(e.code, e.read())
            except OSError:
                return self.send(503, {"error": "7011 底盘遥控服务未运行（web/web.sh start）"})
            return self.send(200, body, "image/jpeg" if path.endswith(".jpg") else "application/json; charset=utf-8")
        self.send(404, {"ok": False, "msg": f"没有 {path}"})

    def do_POST(self):
        b = self.body_json()
        try:
            if self.path == "/api/cmd":
                v = [float(b.get(k, 0)) for k in ("vx", "vy", "wz")]
                safe = bool(b.get("safe", True))
                with demo.lock:
                    demo.cmd = {"v": [round(x, 3) for x in v], "safe": safe, "t": time.time()}
                code, body = teleop_post("/api/cmd", {"vx": v[0], "vy": v[1], "wz": v[2], "safe": safe, "source": "demo"})
                return self.send(code, body)
            if self.path in ("/api/stop", "/api/release"):
                code, body = teleop_post(self.path, {})
                return self.send(code, body)
            if self.path == "/api/demo/start":
                ok, msg = demo.start(str(b.get("name", "")), bool(b.get("record", True)))
                return self.send(200 if ok else 409, {"ok": ok, "msg": msg})
            if self.path == "/api/demo/stop":
                ok, msg = demo.stop()
                return self.send(200 if ok else 409, {"ok": ok, "msg": msg})
            if self.path == "/api/demo/mark":
                return self.send(200, {"ok": demo.mark(b.get("text", ""))})
        except (TypeError, ValueError):
            return self.send(400, {"ok": False, "msg": "参数错误"})
        except OSError:
            return self.send(503, {"ok": False, "msg": "7011 底盘遥控服务未运行（web/web.sh start）"})
        self.send(404, {"ok": False, "msg": f"没有 {self.path}"})


if __name__ == "__main__":
    print(f"Galbot G1 示范录制: http://0.0.0.0:{PORT}", flush=True)
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
