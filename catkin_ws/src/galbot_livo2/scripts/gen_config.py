#!/usr/bin/env python3
"""从 Galbot SDK 读外参和主相机内参，生成 FAST-LIVO2 的标定配置，并记下全部相机的标定与当前关节角。

  sdk_env.sh python3 gen_config.py [--camera left_front] [--out DIR] [--overlay out.jpg]

生成 DIR（默认包内 config/）下：
  g1_calib.yaml    IMU-雷达、雷达-主相机外参，主相机名，IMU 在底盘上的位姿
  camera_g1.yaml   FAST-LIVO2 用的主相机模型（针孔）
  sensors_all.json 环视 4 路 + 头部 2 路相机的内参、在底盘 / 雷达 / IMU 系下的位姿，leg 与 head 关节角
SDK 给的图像可以是已去畸变的，也可以是原始鱼眼（采集服务的 undistort_enabled 决定），按内参的畸变系数自动区分：
鱼眼时 camera_g1.yaml 写的是虚拟针孔相机，sdk_bridge.py 会把主相机图重映射成它再给 FAST-LIVO2（见 camera_model.py）。
相机在躯干上、雷达在底盘上，躯干升降后外参会变：record.sh 每次开始录制都会以 --out <录制目录>/config 重跑本脚本。
--overlay 把一帧点云按生成的外参投影到主相机图像上，用来目检外参是否正确。
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import cv2
import numpy as np

from camera_model import is_fisheye, livo_camera, project
from galbot_io import (ALL_CAMERAS, CAMERAS, IMU, LIDAR, POSE_JOINT_GROUPS, close_robot, lidar_xyz, open_robot,
                       pose_in_base, wait_for)

CONFIG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config")


def fmt(v):
    return "[" + ", ".join(f"{x:.6f}" for x in np.ravel(v)) + "]"


def pose7(T):
    """4x4 -> [x, y, z, qx, qy, qz, qw]（旋转为绕 z 轴等常见情形，取 w 最大的分支即可）。"""
    R = T[:3, :3]
    w = np.sqrt(max(0.0, 1 + np.trace(R))) / 2
    if w > 1e-6:
        q = [(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = np.sqrt(max(0.0, 1 + R[i, i] - R[j, j] - R[k, k])) * 2
        q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
        q[i], q[j], q[k] = s / 4, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s
    return list(T[:3, 3]) + q


def all_sensors(robot, T_b_l, T_b_i):
    """全部相机的内参与位姿（4x4 按行展开），以及 leg / head 关节角。读不到的相机记下错误，不中断。"""
    out = {"time": time.strftime("%Y-%m-%d %H:%M:%S"),
           "note": "T_x_c 为相机光学系在 x 系下的位姿（4x4 行优先），x = base（base_link）/ lidar / imu；"
                   "头部相机的 SDK 外参朝向与图像不符，离线需重新标定",
           "T_base_lidar": T_b_l.ravel().round(6).tolist(), "T_base_imu": T_b_i.ravel().round(6).tolist(),
           "joints": {}, "cameras": {}}
    for g in POSE_JOINT_GROUPS:
        try:
            out["joints"][g] = [round(x, 4) for x in wait_for(lambda: robot.get_joint_positions([g]))]
        except Exception as e:      # noqa: BLE001  SDK 抛出的异常类型不固定
            out["joints"][g] = f"读取失败：{e}"
    for name, s in ALL_CAMERAS.items():
        try:
            T_b_c = pose_in_base(robot, s)
            intr = wait_for(lambda: robot.get_camera_intrinsic(s))
            out["cameras"][name] = {
                "width": intr["width"], "height": intr["height"], "model": intr["distortion_model"],
                "K": [round(x, 6) for x in intr["K"]], "D": list(intr["D"]), "fisheye": is_fisheye(intr),
                "T_base_c": T_b_c.ravel().round(6).tolist(),
                "T_lidar_c": (np.linalg.inv(T_b_l) @ T_b_c).ravel().round(6).tolist(),
                "T_imu_c": (np.linalg.inv(T_b_i) @ T_b_c).ravel().round(6).tolist(),
            }
        except Exception as e:      # noqa: BLE001
            out["cameras"][name] = {"error": str(e)}
    return out


def generate(robot, camera, out, with_all=True):
    """用已经打开的 robot 读外参与主相机内参，写出 out/g1_calib.yaml、camera_g1.yaml（with_all 时另写 sensors_all.json，
    需要 robot 打开了全部相机）。sdk_bridge.py 在导航启动时直接调用它（~calib_out），省掉单独起一个进程再初始化一遍 SDK。
    返回 dict：T_b_c、T_i_l、T_c_l、K、D（主相机原图的内参与畸变系数）、livo（FAST-LIVO2 用的相机）、sensors。"""
    cam = CAMERAS[camera]
    os.makedirs(out, exist_ok=True)
    T_b_l, T_b_i, T_b_c = (pose_in_base(robot, s) for s in (LIDAR, IMU, cam))
    intr = wait_for(lambda: robot.get_camera_intrinsic(cam))   # 刚初始化时返回空字典
    lc = livo_camera(intr)      # 模型不认识时在这里抛 RuntimeError
    sensors = all_sensors(robot, T_b_l, T_b_i) if with_all else None
    if sensors is not None:
        sensors["livo_camera"] = {"camera": camera, **{k: (round(v, 6) if isinstance(v, float) else v) for k, v in lc.items()},
                                  "note": "FAST-LIVO2 实际使用的主相机（针孔，fx..cy 为 scale 之前的值）；"
                                          "rectified 为 true 表示原图是鱼眼、由 sdk_bridge 重映射而来"}
        with open(os.path.join(out, "sensors_all.json"), "w") as f:
            json.dump(sensors, f, indent=1, ensure_ascii=False)

    K, D = intr["K"], list(intr["D"])

    # FAST-LIVO2 约定：extrinsic_R/T 是雷达在 IMU 系下的位姿；Rcl/Pcl 把雷达系的点变到相机系
    T_i_l = np.linalg.inv(T_b_i) @ T_b_l
    T_c_l = np.linalg.inv(T_b_c) @ T_b_l

    with open(os.path.join(out, "g1_calib.yaml"), "w") as f:
        f.write(f"""# 由 scripts/gen_config.py 从 Galbot SDK 生成，勿手改
galbot:
  main_camera: {camera}
  imu_in_base: {fmt(pose7(T_b_i))}   # [x y z qx qy qz qw]，FAST-LIVO2 位姿（IMU）换算到底盘用

extrin_calib:
  extrinsic_T: {fmt(T_i_l[:3, 3])}
  extrinsic_R: {fmt(T_i_l[:3, :3])}
  Rcl: {fmt(T_c_l[:3, :3])}
  Pcl: {fmt(T_c_l[:3, 3])}
""")
    src = (f"SDK 给的是原始鱼眼图（{intr['width']}x{intr['height']}，fx {K[0]:.2f}，D {fmt(D)}），"
           "这里是 sdk_bridge 重映射出的虚拟针孔相机") if lc["rectified"] else "SDK 给的是已去畸变的图，针孔投影"
    with open(os.path.join(out, "camera_g1.yaml"), "w") as f:
        # EquidistantCamera 且畸变系数为 0 时，vikit 按针孔投影
        f.write(f"""# 由 scripts/gen_config.py 从 Galbot SDK 生成，勿手改。{camera}，{src}
cam_model: EquidistantCamera
cam_width: {lc['width']}
cam_height: {lc['height']}
scale: {lc['scale']}
cam_fx: {lc['fx']:.6f}
cam_fy: {lc['fy']:.6f}
cam_cx: {lc['cx']:.6f}
cam_cy: {lc['cy']:.6f}
k1: 0.0
k2: 0.0
k3: 0.0
k4: 0.0
""")
    return {"T_b_c": T_b_c, "T_i_l": T_i_l, "T_c_l": T_c_l, "K": K, "D": D, "livo": lc, "sensors": sensors}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", default="left_front", choices=list(CAMERAS))
    ap.add_argument("--out", default=CONFIG_DIR, help="输出目录（默认包内 config/）")
    ap.add_argument("--overlay", help="保存点云投影图的路径")
    args = ap.parse_args()
    cam = CAMERAS[args.camera]

    robot = open_robot({LIDAR, IMU, *ALL_CAMERAS.values()})
    try:
        try:
            g = generate(robot, args.camera, args.out)
        except RuntimeError as e:
            sys.exit(str(e))
        lidar = wait_for(lambda: robot.get_lidar_data(LIDAR)) if args.overlay else None
        jpg = wait_for(lambda: robot.get_rgb_data(cam)) if args.overlay else None
    finally:
        close_robot(robot)
    T_b_c, T_i_l, T_c_l, K, D, sensors = g["T_b_c"], g["T_i_l"], g["T_c_l"], g["K"], g["D"], g["sensors"]
    lc = g["livo"]
    print("主相机图像：%s；FAST-LIVO2 用 %dx%d（scale %.2f）fx %.2f" % (
        "原始鱼眼，由 sdk_bridge 重映射成针孔" if lc["rectified"] else "已去畸变", lc["width"], lc["height"], lc["scale"], lc["fx"]))
    print("extrinsic_T", fmt(T_i_l[:3, 3]))
    print("extrinsic_R", fmt(T_i_l[:3, :3]))
    print("Rcl", fmt(T_c_l[:3, :3]))
    print("Pcl", fmt(T_c_l[:3, 3]))
    print("主相机离地（底盘系 z）%.3f m，关节角 %s" % (T_b_c[2, 3], sensors["joints"]))
    print("已写入", args.out)

    if args.overlay:
        xyz = lidar_xyz(lidar)
        rng = np.linalg.norm(xyz, axis=1)
        for r in (0.3, 0.5, 0.8, 1.2):
            print(f"距雷达 {r} m 内的点：{np.sum(rng < r)} / {len(rng)}")
        pc = xyz @ T_c_l[:3, :3].T + T_c_l[:3, 3]
        uv, theta = project(pc, K, D)      # 投到 SDK 原图上（鱼眼就按鱼眼模型投）
        img = cv2.imdecode(np.frombuffer(jpg["data"], np.uint8), cv2.IMREAD_COLOR)
        h, w = img.shape[:2]
        ok = (theta < np.radians(95 if lc["rectified"] else 85)) & (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
        dist = np.linalg.norm(pc[ok], axis=1)
        colors = cv2.applyColorMap(np.clip(dist / 8 * 255, 0, 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_JET)
        for (u, v), c in zip(uv[ok].astype(int), colors[:, 0]):
            cv2.circle(img, (u, v), 2, tuple(int(x) for x in c), -1)
        cv2.imwrite(args.overlay, img)
        dt = (jpg["header"]["timestamp_ns"] - lidar["header"]["timestamp_ns"]) / 1e6
        print(f"投影 {ok.sum()} 点到 {args.overlay}（图像与点云时间差 {dt:.0f} ms，静止时不影响）")


if __name__ == "__main__":
    main()
