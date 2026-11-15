"""主相机模型：SDK 给的图像有两种，按内参自动区分。

  已去畸变（采集服务 undistort_enabled=true）：畸变系数全 0，图像是针孔投影，直接给 FAST-LIVO2。
  原始鱼眼（undistort_enabled=false）：Kannala-Brandt 模型，畸变系数非 0，视场约 190°。
      FAST-LIVO2 视觉部分的投影雅可比按针孔写死，直接喂鱼眼图会算错，所以由 sdk_bridge.py 把主相机图
      重映射成一个虚拟针孔相机的图再发给它；虚拟相机与真实相机同光心、同朝向，外参不变。
      录包里的各路 JPEG 仍是原始鱼眼图，内参与畸变系数记在 sensors_all.json。

gen_config.py（写 camera_g1.yaml）和 sdk_bridge.py（发图）都从这里取虚拟相机参数，保证两边一致。
"""
import cv2
import numpy as np

UNDISTORTED_SCALE = 0.5     # 已去畸变的图（1280x960）：FAST-LIVO2 内部再缩一半到 640x480 处理，Orin 上省算力
LIVO_SIZE = (640, 480)      # 鱼眼时虚拟针孔图的宽高，直接按这个尺寸重映射，FAST-LIVO2 不再缩


def is_fisheye(intr):
    return any(abs(d) > 1e-9 for d in intr["D"])


def check_model(intr):
    if intr["distortion_model"] != "kannala_brandt" or len(intr["D"]) != 4:
        raise RuntimeError(f"相机模型是 {intr['distortion_model']} D={list(intr['D'])}，只支持 kannala_brandt（4 个畸变系数）")


def livo_camera(intr):
    """FAST-LIVO2 用的针孔相机：width / height / scale（FAST-LIVO2 内部缩放）/ fx fy cx cy（缩放前）/ rectified。

    鱼眼时的虚拟针孔相机：把原图等比缩到宽 640，焦距同比缩小，上下各裁掉一些到 480 行。
    这与采集服务自己去畸变的做法相同，得到的视场（水平约 123°）与已去畸变模式基本一致。
    """
    check_model(intr)
    K, w, h = intr["K"], intr["width"], intr["height"]
    if not is_fisheye(intr):
        return {"width": w, "height": h, "scale": UNDISTORTED_SCALE, "fx": K[0], "fy": K[4], "cx": K[2], "cy": K[5],
                "rectified": False}
    W, H = LIVO_SIZE
    s = W / w
    # 像素中心在整数坐标上：缩放 s 后 u' = (u + 0.5) s - 0.5
    return {"width": W, "height": H, "scale": 1.0, "fx": K[0] * s, "fy": K[4] * s,
            "cx": (K[2] + 0.5) * s - 0.5, "cy": (K[5] + 0.5) * s - 0.5 - (h * s - H) / 2, "rectified": True}


class Rectifier:
    """原始鱼眼 JPEG -> 虚拟针孔 bgr8 图。解码时先缩一半（libjpeg 直接出半分辨率，比全尺寸解码快几倍）再重映射。"""

    def __init__(self, intr):
        self.intr, self.cam = intr, livo_camera(intr)
        self.maps, self.shape = None, None

    def build(self, shape):
        """按实际解码出来的尺寸建映射表（解码缩小倍数由图像尺寸反推，尺寸变了会重建）。"""
        K, c = self.intr["K"], self.cam
        r = self.intr["width"] / shape[1]
        Kr = np.array([[K[0] / r, 0, (K[2] + 0.5) / r - 0.5], [0, K[4] / r, (K[5] + 0.5) / r - 0.5], [0, 0, 1]])
        Kn = np.array([[c["fx"], 0, c["cx"]], [0, c["fy"], c["cy"]], [0, 0, 1]])
        D = np.array(self.intr["D"], dtype=np.float64).reshape(4, 1)
        self.maps = cv2.fisheye.initUndistortRectifyMap(Kr, D, np.eye(3), Kn, (c["width"], c["height"]), cv2.CV_16SC2)
        self.shape = tuple(shape[:2])

    def __call__(self, jpg):
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if tuple(img.shape[:2]) != self.shape:
            self.build(img.shape)
        return cv2.remap(img, self.maps[0], self.maps[1], cv2.INTER_LINEAR)


def project(xyz_cam, K, D=None):
    """相机系下的点投影到原图像素，返回 (uv, theta)，theta 为与光轴的夹角。
    D 全 0（或不给）按针孔；否则按 Kannala-Brandt：像平面半径 = f·θ·(1 + k1θ² + k2θ⁴ + k3θ⁶ + k4θ⁸)。"""
    x, y, z = np.asarray(xyz_cam, dtype=np.float64).T
    r = np.hypot(x, y)
    theta = np.arctan2(r, z)
    if D is None or not any(abs(d) > 1e-9 for d in D):
        zs = np.where(z > 1e-9, z, np.nan)      # 身后的点没有针孔投影
        return np.stack([K[0] * x / zs + K[2], K[4] * y / zs + K[5]], axis=1), theta
    t2 = theta * theta
    thetad = theta * (1 + t2 * (D[0] + t2 * (D[1] + t2 * (D[2] + t2 * D[3]))))
    s = np.where(r > 1e-9, thetad / np.maximum(r, 1e-9), 0)
    return np.stack([K[0] * x * s + K[2], K[4] * y * s + K[5]], axis=1), theta
