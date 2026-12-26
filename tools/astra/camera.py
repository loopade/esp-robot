"""Astra Pro Plus（PID 0x060F）深度采集入口。

为什么需要本模块
----------------
OrbbecSDK v1.10.37 在本机打不开 060F，原因不在驱动，而在 SDK 自己的路径解析
（完整取证见 ASTRA_CAMERA.md 第二节）：

1. 枚举阶段：SDK 拿到 060F 复合设备的父节点后，用 ob_usb.dll 的
   ``libusb_get_interface_path()`` 取 MI_00 子接口路径，对 obdrv4 绑定的接口返回
   NULL，该端口被当作「没有 interface url」丢弃；
2. 打开阶段：补齐路径后，SDK 用**父设备路径**和 **MI_00 路径**做比较，两者永不
   相等，于是 ``Open device by path failed``。

本模块只 patch 当前进程内 OrbbecSDK.dll 的两个导入槽（让父设备也报 MI_00 路径），
不改驱动、不改注册表、不改系统文件，进程退出即失效。实测结果：枚举 1 台、
固件 RD2510、深度 Y16 614400 B/帧、单位 mm、27 fps。

依赖的 SDK
----------
精简包（lib + config + include）默认从 ``A:/工具/astra/OrbbecSDK_v1.10.37_min``
读取，可用环境变量 ``ORBBEC_SDK_DIR`` 覆盖。SDK 是厂商二进制，不入 git。

用法
----
    from camera import Astra, load_calibration
    with Astra.open() as cam:
        frames = cam.depth_frames(30)
"""
from __future__ import annotations

import ctypes
import ctypes.wintypes as wt
import json
import os
import uuid

import numpy as np

DEFAULT_PID = 0x060F
PRIVATE_IFACE_GUID = "c3b5f022-5a42-1980-1909-ea72095601b1"

OB_SENSOR_DEPTH = 3
OB_FORMAT_Y11 = 11          # 请求格式；实际下发 Y16，见下方 note
OB_FORMAT_Y16 = 8

V = ctypes.c_void_p
P = ctypes.POINTER(ctypes.c_void_p)

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_PATH = os.path.join(HERE, "..", "..", "pc", "calibration", "astra_pro_plus_060F.json")

_k32 = ctypes.WinDLL("kernel32", use_last_error=True)
_k32.GetProcAddress.argtypes = [ctypes.c_void_p, wt.LPCSTR]
_k32.GetProcAddress.restype = ctypes.c_void_p
_k32.VirtualProtect.argtypes = [ctypes.c_void_p, ctypes.c_size_t, wt.DWORD, ctypes.POINTER(wt.DWORD)]
_k32.VirtualProtect.restype = wt.BOOL

_cfgmgr32 = ctypes.WinDLL("cfgmgr32", use_last_error=True)
_cfgmgr32.CM_Get_Device_Interface_List_SizeW.argtypes = [
    ctypes.POINTER(wt.ULONG), ctypes.POINTER(ctypes.c_ubyte), wt.LPCWSTR, wt.ULONG]
_cfgmgr32.CM_Get_Device_Interface_List_SizeW.restype = wt.ULONG
_cfgmgr32.CM_Get_Device_Interface_ListW.argtypes = [
    ctypes.POINTER(ctypes.c_ubyte), wt.LPCWSTR, ctypes.c_wchar_p, wt.ULONG, wt.ULONG]
_cfgmgr32.CM_Get_Device_Interface_ListW.restype = wt.ULONG

_FUNC6 = ctypes.CFUNCTYPE(V, V, V, V, V, V, V)
_installed = {"done": False, "path": None, "buf": None}


# --------------------------------------------------------------------------- SDK 定位
def sdk_root() -> str:
    for cand in (
        os.environ.get("ORBBEC_SDK_DIR"),
        r"A:/工具/astra/OrbbecSDK_v1.10.37_min",
        os.path.join(HERE, "..", "..", ".workbuddy", "tmp", "obsdk-v1", "sdk"),
    ):
        if cand and os.path.isdir(os.path.join(cand, "lib")):
            return os.path.abspath(cand)
    raise RuntimeError("找不到 OrbbecSDK v1 的 lib 目录，请设 ORBBEC_SDK_DIR")


def find_interface(pid_mark: str = f"PID_{DEFAULT_PID:04X}&MI_00") -> str | None:
    """查 CM 里 060F 深度接口的真实路径（{c3b5f022-...} 私有接口）。"""
    u = uuid.UUID(PRIVATE_IFACE_GUID)
    g = (ctypes.c_ubyte * 16)(*u.bytes_le)
    size = wt.ULONG(0)
    if _cfgmgr32.CM_Get_Device_Interface_List_SizeW(ctypes.byref(size), g, None, 0) != 0:
        return None
    if size.value <= 1:
        return None
    buf = ctypes.create_unicode_buffer(size.value)
    if _cfgmgr32.CM_Get_Device_Interface_ListW(g, None, buf, size.value, 0) != 0:
        return None
    for item in buf[:].split("\x00"):
        if item and pid_mark in item.upper():
            return item
    return None


# --------------------------------------------------------------------- 进程内 IAT patch
def _iter_iat_slots(hmod):
    e_lfanew = ctypes.c_uint32.from_address(hmod + 0x3C).value
    opt = hmod + e_lfanew + 4 + 20
    pe32plus = ctypes.c_uint16.from_address(opt).value == 0x20B
    dd = opt + (112 if pe32plus else 96)
    imp_rva = ctypes.c_uint32.from_address(dd + 8).value
    nsec = ctypes.c_uint16.from_address(hmod + e_lfanew + 4 + 2).value
    opt_size = ctypes.c_uint16.from_address(hmod + e_lfanew + 4 + 16).value
    sec_off = opt + opt_size

    def rva2va(rva):
        for i in range(nsec):
            s = sec_off + i * 40
            vsize = ctypes.c_uint32.from_address(s + 8).value
            va = ctypes.c_uint32.from_address(s + 12).value
            if va <= rva < va + max(vsize, 0x1000):
                return hmod + rva
        return None

    desc = rva2va(imp_rva)
    if not desc:
        return
    step = 8 if pe32plus else 4
    idx = 0
    while True:
        d = desc + idx * 20
        ilt = ctypes.c_uint32.from_address(d).value
        name_rva = ctypes.c_uint32.from_address(d + 12).value
        iat_rva = ctypes.c_uint32.from_address(d + 16).value
        if name_rva == 0:
            break
        thunk = rva2va(ilt or iat_rva)
        iat = rva2va(iat_rva)
        j = 0
        while thunk:
            word = ctypes.c_uint64 if pe32plus else ctypes.c_uint32
            val = word.from_address(thunk + j * step).value
            if val == 0 or (pe32plus and (val >> 63)):
                break
            hn = rva2va(val & 0x7FFFFFFF)
            if iat and hn:
                yield ctypes.string_at(hn + 2).decode(errors="ignore"), iat + j * step
            j += 1
        idx += 1


def _patch_slot(slot, new: int) -> bool:
    word = ctypes.c_uint64 if ctypes.sizeof(ctypes.c_void_p) == 8 else ctypes.c_uint32
    if word.from_address(slot).value == new:
        return False
    prot = wt.DWORD()
    _k32.VirtualProtect(slot, ctypes.sizeof(ctypes.c_void_p), 0x04, ctypes.byref(prot))
    word.from_address(slot).value = new
    _k32.VirtualProtect(slot, ctypes.sizeof(ctypes.c_void_p), prot.value, ctypes.byref(prot))
    return True


def _read_cstr(addr, maxlen=400):
    if not addr:
        return None
    out = bytearray()
    for i in range(maxlen):
        try:
            b = ctypes.c_ubyte.from_address(addr + i).value
        except Exception:
            return None
        if b == 0:
            break
        out.append(b)
    return out.decode("utf-8", "replace")


def _install(target_path: str, pid: int = DEFAULT_PID) -> str:
    """装载 SDK 并 patch 两个导入槽；返回 SDK 根目录。

    patch 是进程级的，装了就是装了：同进程第二次调用不会重装（重装会变成 hook 套
    hook 而递归），只校验 PID 一致——本机同时插着 0401 和 060F，跨 PID 复用会拿到
    错的接口路径，所以直接报错而不是悄悄跑。
    """
    root = sdk_root()
    lib_dir = os.path.join(root, "lib")
    if _installed["done"]:
        if _installed["pid"] != pid:
            raise RuntimeError(
                f"本进程已按 PID 0x{_installed['pid']:04X} 打过补丁，不能再打开 0x{pid:04X}；"
                "要换设备请起新进程")
        return root
    os.add_dll_directory(lib_dir)

    usb = ctypes.WinDLL(os.path.join(lib_dir, "ob_usb.dll"))
    p_iface = _k32.GetProcAddress(usb._handle, b"libusb_get_interface_path")
    p_win = _k32.GetProcAddress(usb._handle, b"libusb_get_windows_path")
    if not p_iface or not p_win:
        raise RuntimeError("ob_usb.dll 缺少 libusb_get_interface_path / libusb_get_windows_path")
    real_iface = _FUNC6(p_iface)
    real_win = _FUNC6(p_win)

    buf = ctypes.create_string_buffer(target_path.encode("utf-8"), len(target_path) + 1)
    _installed["buf"] = buf            # 回调返回的指针一直指向这块内存

    def is_parent_of_target(ptr) -> bool:
        s = _read_cstr(ptr)
        return bool(s) and f"PID_{pid:04X}" in s.upper() and "MI_" not in s.upper()

    @_FUNC6
    def hook_iface(a0, a1, a2, a3, a4, a5):
        r = real_iface(a0, a1, a2, a3, a4, a5)
        if r:
            return r
        if is_parent_of_target(real_win(a0, 0, 0, 0, 0, 0)):
            return ctypes.cast(buf, V).value
        return r

    @_FUNC6
    def hook_winpath(a0, a1, a2, a3, a4, a5):
        r = real_win(a0, a1, a2, a3, a4, a5)
        # 让父设备和 MI_00 报同一条路径，SDK 内部的父子比较自然成立
        if is_parent_of_target(r):
            return ctypes.cast(buf, V).value
        return r

    sdk = ctypes.WinDLL(os.path.join(lib_dir, "OrbbecSDK.dll"))
    patched = 0
    for fname, slot in _iter_iat_slots(sdk._handle):
        if fname == "libusb_get_interface_path":
            patched += _patch_slot(slot, ctypes.cast(hook_iface, V).value)
        elif fname == "libusb_get_windows_path":
            patched += _patch_slot(slot, ctypes.cast(hook_winpath, V).value)
    if patched == 0:
        raise RuntimeError("两个导入槽都没 patch 上，SDK 版本可能变了")

    _installed["done"] = True
    _installed["pid"] = pid
    _installed["hooks"] = (hook_iface, hook_winpath)   # 防止 python 回调被回收
    return root


# --------------------------------------------------------------------------- 标定
def _bind(lib, name, argtypes, restype):
    f = getattr(lib, name)
    f.argtypes = argtypes
    f.restype = restype
    return f


class _Intrinsic(ctypes.Structure):
    _fields_ = [("fx", ctypes.c_float), ("fy", ctypes.c_float), ("cx", ctypes.c_float),
                ("cy", ctypes.c_float), ("width", ctypes.c_int16), ("height", ctypes.c_int16)]


class _Distortion(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("k1", "k2", "k3", "k4", "k5", "k6", "p1", "p2")]


class _Extrinsic(ctypes.Structure):
    _fields_ = [("rot", ctypes.c_float * 9), ("trans", ctypes.c_float * 3)]


class _CameraParam(ctypes.Structure):
    _fields_ = [("depthIntrinsic", _Intrinsic), ("rgbIntrinsic", _Intrinsic),
                ("depthDistortion", _Distortion), ("rgbDistortion", _Distortion),
                ("transform", _Extrinsic), ("isMirrored", ctypes.c_bool)]


def load_calibration(path: str = CALIB_PATH) -> dict:
    with open(path, encoding="utf-8") as fh:
        return json.load(fh)


def opencv_distortion(calib: dict, which: str = "depth") -> np.ndarray:
    """把 SDK 的 8 元组 [k1,k2,k3,k4,k5,k6,p1,p2] 转成 OpenCV 参数。

    k4–k6 全为 0 时返回 5 元 [k1,k2,p1,p2,k3]，否则返回 8 元
    [k1,k2,p1,p2,k3,k4,k5,k6]。直接按原顺序塞给 cv2 会把 k3 当 p1。
    """
    k1, k2, k3, k4, k5, k6, p1, p2 = calib[which]["distortion"]
    if k4 == k5 == k6 == 0:
        return np.array([k1, k2, p1, p2, k3], dtype=np.float64)
    return np.array([k1, k2, p1, p2, k3, k4, k5, k6], dtype=np.float64)


def camera_matrix(calib: dict, which: str = "depth") -> np.ndarray:
    c = calib[which]
    return np.array([[c["fx"], 0, c["cx"]], [0, c["fy"], c["cy"]], [0, 0, 1]], dtype=np.float64)


def depth_to_xyz(depth_mm: np.ndarray, calib: dict, undistort: bool = True) -> np.ndarray:
    """深度图（mm, 0 表示无效）→ 相机系点云 (H,W,3)，单位 mm，无效点为 0。

    默认先去畸变再反投。出厂深度畸变 k1=-0.080、k2=+0.234 不小：画面中心几乎
    不动（100 mm 竖放差 0.05 mm），但左边缘 u≈75 的两点间距会被压掉 1.4%，
    这是「横放测出来偏小 2~3%」的主因。过去针孔直投只因靶标恰好摆在中心才碰巧
    对；任务 F 的四角/三档误差表必须按真实畸变处理，否则误差全归给位置。
    传 ``undistort=False`` 可退回旧的针孔公式（历史数据对照用）。
    """
    c = calib["depth"]
    z = depth_mm.astype(np.float32)
    h, w = z.shape
    if undistort:
        import cv2
        u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
        pts = np.stack([u.ravel(), v.ravel()], axis=1).astype(np.float64)
        uv = cv2.undistortPoints(pts.reshape(-1, 1, 2), camera_matrix(calib, "depth"),
                                 opencv_distortion(calib, "depth"), None,
                                 camera_matrix(calib, "depth")).reshape(h, w, 2)
        du = uv[:, :, 0] - c["cx"]
        dv = uv[:, :, 1] - c["cy"]
    else:
        u, v = np.meshgrid(np.arange(w), np.arange(h))
        du = u - c["cx"]
        dv = v - c["cy"]
    x = du * z / c["fx"]
    y = dv * z / c["fy"]
    xyz = np.stack([x, y, z], axis=-1)
    xyz[z == 0] = 0
    return xyz


# --------------------------------------------------------------------------- 设备
class Astra:
    """一台已打开的 060F。用 ``Astra.open()`` 构造，支持 with 语句。"""

    def __init__(self, sdk, dev, calib):
        self._sdk = sdk
        self._dev = dev
        self.calib = calib
        self._pipeline = None
        self._config = None

    @classmethod
    def open(cls, pid: int = DEFAULT_PID) -> "Astra":
        target = find_interface(f"PID_{pid:04X}&MI_00")
        if not target:
            raise RuntimeError(f"CM 里找不到 PID_{pid:04X}&MI_00 的接口路径：相机没插，或深度接口没绑 obdrv4")
        root = _install(target, pid)
        lib = ctypes.WinDLL(os.path.join(root, "lib", "OrbbecSDK.dll"))

        ob_set_severity = _bind(lib, "ob_set_logger_severity", [ctypes.c_int, P], None)
        ob_create_context = _bind(lib, "ob_create_context", [P], V)
        ob_create_context_cfg = _bind(lib, "ob_create_context_with_config", [ctypes.c_char_p, P], V)
        ob_query_list = _bind(lib, "ob_query_device_list", [V, P], V)
        ob_count = _bind(lib, "ob_device_list_device_count", [V, P], ctypes.c_uint32)
        ob_pid = _bind(lib, "ob_device_list_get_device_pid", [V, ctypes.c_uint32, P], ctypes.c_int)
        ob_uid = _bind(lib, "ob_device_list_get_device_uid", [V, ctypes.c_uint32, P], ctypes.c_char_p)
        ob_get_dev = _bind(lib, "ob_device_list_get_device", [V, ctypes.c_uint32, P], V)
        ob_param_list = _bind(lib, "ob_device_get_calibration_camera_param_list", [V, P], V)
        ob_pcount = _bind(lib, "ob_camera_param_list_count", [V, P], ctypes.c_uint32)
        ob_pget = _bind(lib, "ob_camera_param_list_get_param", [V, ctypes.c_uint32, P], _CameraParam)
        ob_err = _bind(lib, "ob_error_message", [V], ctypes.c_char_p)
        ob_del_err = _bind(lib, "ob_delete_error", [V], None)

        err = V()
        # 顺序有讲究：先建 context 再设日志级别，反过来曾崩 0xc000001d
        cfg_path = os.path.join(root, "config", "OrbbecSDKConfig_v1.0.xml")
        ctx = ob_create_context_cfg(cfg_path.encode(), ctypes.byref(err)) if os.path.exists(cfg_path) else None
        ctx = ctx or ob_create_context(ctypes.byref(err))
        if not ctx:
            raise RuntimeError("创建 context 失败")
        ob_set_severity(2, ctypes.byref(err))

        dl = ob_query_list(ctx, ctypes.byref(err))
        n = ob_count(dl, ctypes.byref(err))
        if n == 0:
            raise RuntimeError("枚举不到设备（patch 未生效或相机未插）")
        idx = next((i for i in range(n) if (ob_pid(dl, i, ctypes.byref(err)) & 0xFFFF) == pid), None)
        if idx is None:
            raise RuntimeError(f"枚举到 {n} 台，但没有 PID 0x{pid:04X}")
        dev = ob_get_dev(dl, idx, ctypes.byref(err))
        if err.value:
            msg = ob_err(err).decode(errors="replace")
            ob_del_err(err)
            err.value = None
            raise RuntimeError("打开设备失败：" + msg)

        calib = load_calibration()
        uid = ob_uid(dl, idx, ctypes.byref(err))
        uid = uid.decode(errors="replace") if uid else None
        # SDK 的 device uid 由 USB 端口路径生成（如 MI_00#7&351a732&0&0000 -> 7351a73200000），
        # 不是相机序列号；同一台相机换 USB 口就会变，不能当作「是不是同一台」的判据。
        # 仅在显式要求严格核对时才拒绝，默认记录差异供追溯。
        if uid and uid != calib.get("uid") and os.environ.get("ASTRA_STRICT_UID") == "1":
            raise RuntimeError(f"设备 uid {uid} 与标定文件 {calib.get('uid')} 不符（严格模式）")
        if uid and uid != calib.get("uid"):
            print(f"[提示] SDK uid={uid} 与标定记录 {calib.get('uid')} 不同；"
                  "该 uid 来自 USB 端口路径，换口即变，非设备序列号，继续按同型号出厂标定使用")
        return cls(lib, dev, calib)

    def _ensure_stream(self):
        if self._pipeline:
            return
        lib = self._sdk
        err = V()
        ob_create_pipeline = _bind(lib, "ob_create_pipeline_with_device", [V, P], V)
        ob_create_config = _bind(lib, "ob_create_config", [P], V)
        ob_enable_video = _bind(lib, "ob_config_enable_video_stream",
                                [V, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, P], None)
        ob_start = _bind(lib, "ob_pipeline_start_with_config", [V, V, P], None)
        ob_err = _bind(lib, "ob_error_message", [V], ctypes.c_char_p)

        c = self.calib["depth"]
        pipe = ob_create_pipeline(self._dev, ctypes.byref(err))
        # SDK 会在这里报 "Current device does not support frame sync!" 的 warning，
        # 它在内部退回关闭帧同步，不影响深度流，无需处理。
        conf = ob_create_config(ctypes.byref(err))
        ob_enable_video(conf, OB_SENSOR_DEPTH, c["width"], c["height"], 30, OB_FORMAT_Y11, ctypes.byref(err))
        ob_start(pipe, conf, ctypes.byref(err))
        if err.value:
            raise RuntimeError("启动深度流失败：" + ob_err(err).decode(errors="replace"))
        self._pipeline, self._config = pipe, conf

    def depth_frames(self, n: int = 30, timeout_ms: int = 2000) -> list[dict]:
        """连续取 n 帧深度。每帧是 dict：depth(uint16 mm)、index、timestamp_us。"""
        self._ensure_stream()
        lib = self._sdk
        err = V()
        ob_wait = _bind(lib, "ob_pipeline_wait_for_frameset", [V, ctypes.c_uint32, P], V)
        ob_depth_of = _bind(lib, "ob_frameset_depth_frame", [V, P], V)
        ob_fmt = _bind(lib, "ob_frame_format", [V, P], ctypes.c_int)
        ob_w = _bind(lib, "ob_video_frame_width", [V, P], ctypes.c_uint32)
        ob_h = _bind(lib, "ob_video_frame_height", [V, P], ctypes.c_uint32)
        ob_size = _bind(lib, "ob_frame_data_size", [V, P], ctypes.c_uint32)
        ob_data = _bind(lib, "ob_frame_data", [V, P], V)
        ob_idx = _bind(lib, "ob_frame_index", [V, P], ctypes.c_uint64)
        ob_ts = _bind(lib, "ob_frame_time_stamp_us", [V, P], ctypes.c_uint64)
        ob_del_frameset = _bind(lib, "ob_delete_frameset", [V, P], None)

        out = []
        while len(out) < n:
            fs = ob_wait(self._pipeline, timeout_ms, ctypes.byref(err))
            if not fs:
                break
            try:
                f = ob_depth_of(fs, ctypes.byref(err))
                if not f:
                    continue
                fmt = ob_fmt(f, ctypes.byref(err))
                w, h = ob_w(f, ctypes.byref(err)), ob_h(f, ctypes.byref(err))
                size = ob_size(f, ctypes.byref(err))
                if fmt != OB_FORMAT_Y16:
                    raise RuntimeError(f"深度格式 {fmt} 不是 Y16，单位可能不是 mm")
                raw = ctypes.string_at(ob_data(f, ctypes.byref(err)), size)
                out.append({
                    "depth": np.frombuffer(raw, dtype=np.uint16).reshape(h, w).copy(),
                    "index": ob_idx(f, ctypes.byref(err)),
                    "timestamp_us": ob_ts(f, ctypes.byref(err)),
                })
            finally:
                ob_del_frameset(fs, ctypes.byref(err))
        return out

    def close(self):
        lib, err = self._sdk, V()
        if self._pipeline:
            _bind(lib, "ob_pipeline_stop", [V, P], None)(self._pipeline, ctypes.byref(err))
            _bind(lib, "ob_delete_pipeline", [V, P], None)(self._pipeline, ctypes.byref(err))
            self._pipeline = None
        if self._config:
            _bind(lib, "ob_delete_config", [V, P], None)(self._config, ctypes.byref(err))
            self._config = None
        if self._dev:
            _bind(lib, "ob_delete_device", [V, P], None)(self._dev, ctypes.byref(err))
            self._dev = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
