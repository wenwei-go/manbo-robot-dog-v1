"""
hand_identify.py
基于 MediaPipe HandLandmarker（新版 tasks API）的手势识别 + bleak BLE 透传发送。

识别三种手势，并在手势稳定变化时通过 BLE 透传向 DX-BT24（STM32 机器狗从机）发送 1 个字节指令：
    0x05 = 前进（张开五指）
    0x06 = 后退（握拳）
    0x07 = 转圈·原地打转（两根手指）
从机端 USART3 循环 DMA 接收后由主循环执行动作（见 源码/MyDriver/RobotControl.c 的指令分发）。

用法：
    python hand_identify.py [设备名关键字或MAC地址]
    例如：python hand_identify.py BT24
    或   ：python hand_identify.py AA:BB:CC:DD:EE:FF
    传空字符串跳过蓝牙（仅本地识别）：python hand_identify.py ""

提醒：运行前请先断开手机端对 BT24 的连接；BT24 是 BLE 模块，无需在 Windows 蓝牙设置里手动配对。

按键测试：1=前进(0x05)  2=后退(0x06)  3=转圈(0x07)  q=退出
"""

import asyncio
import math
import os
import sys
import threading
import time

import cv2
from mediapipe import Image, ImageFormat
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

# ============================ 配置区 ============================
BLE_DEVICE_KEYWORD = "BT24"   # BLE 设备名包含匹配关键字（不区分大小写）；命令行第一个参数可覆盖为设备名关键字或 MAC 地址
BLE_WRITE_UUIDS = [           # DX-BT24 透传可写特征值（按顺序自动选取第一个存在的）
    "0000ffe1-0000-1000-8000-00805f9b34fb",
    "0000ffe2-0000-1000-8000-00805f9b34fb",
]

DEBOUNCE_FRAMES = 3             # 手势连续保持多少“真实识别帧”才确认（防抖）
FINGER_ANGLE_THRESHOLD = 55     # 指骨夹角小于该角度(°)判定为伸直
DETECT_EVERY_N_FRAMES = 3       # 隔几帧做一次 MediaPipe 推理

# 手势编码（发给从机的指令字节），与从机 RobotControl.c 的 case 对应
CMD_OPEN = 0x05   # 张开五指 → 前进
CMD_FIST = 0x06   # 握拳 → 后退
CMD_TWO  = 0x07   # 两根手指 → 转圈（原地打转）

GESTURE_NONE = 0
GESTURE_OPEN = 1
GESTURE_FIST = 2
GESTURE_TWO  = 3

GESTURE_LABELS = {
    GESTURE_NONE: "NONE",
    GESTURE_OPEN: "OPEN (0x05)",
    GESTURE_FIST: "FIST (0x06)",
    GESTURE_TWO:  "TWO (0x07)",
}
GESTURE_CMDS = {
    GESTURE_OPEN: CMD_OPEN,
    GESTURE_FIST: CMD_FIST,
    GESTURE_TWO:  CMD_TWO,
}
# ================================================================

# 1. 初始化 MediaPipe HandLandmarker（新版 tasks API，需要 .task 模型文件）
BaseOptions = mp_python.BaseOptions
HandLandmarker = vision.HandLandmarker
HandLandmarkerOptions = vision.HandLandmarkerOptions
VisionRunningMode = vision.RunningMode

# 模型文件放在脚本同目录，用绝对路径避免运行目录不同导致找不到
MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hand_landmarker.task")

options = HandLandmarkerOptions(
    base_options=BaseOptions(model_asset_path=MODEL_PATH),
    running_mode=VisionRunningMode.VIDEO,   # 视频流模式
    num_hands=1,
    min_hand_detection_confidence=0.5,
    min_hand_presence_confidence=0.5,
    min_tracking_confidence=0.5,
)
landmarker = HandLandmarker.create_from_options(options)

# 新版没有 drawing_utils，手动定义手部骨架连接关系（21 个关键点）
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),            # 拇指
    (0, 5), (5, 6), (6, 7), (7, 8),            # 食指
    (5, 9), (9, 10), (10, 11), (11, 12),       # 中指
    (9, 13), (13, 14), (14, 15), (15, 16),     # 无名指
    (13, 17), (17, 18), (18, 19), (19, 20),    # 小指
    (0, 17),                                   # 掌心
]


# 2. 手势判断
def _is_finger_extended(lm, mcp_idx, pip_idx, tip_idx, angle_threshold=FINGER_ANGLE_THRESHOLD):
    """判断一根手指是否伸直：PIP 关节处近节指骨方向(pip-mcp)与远端方向(tip-pip)的夹角小于阈值即伸直。"""
    a = (lm[pip_idx].x - lm[mcp_idx].x, lm[pip_idx].y - lm[mcp_idx].y)
    b = (lm[tip_idx].x - lm[pip_idx].x, lm[tip_idx].y - lm[pip_idx].y)
    na, nb = math.hypot(*a), math.hypot(*b)
    if na == 0 or nb == 0:
        return False
    cos_val = max(-1.0, min(1.0, (a[0] * b[0] + a[1] * b[1]) / (na * nb)))
    return math.degrees(math.acos(cos_val)) < angle_threshold


def _is_thumb_open(lm):
    """拇指伸直：与左右手、镜像无关。比较指尖(4)与指间关节(3)到小指根部(17)的距离。"""
    d4 = math.hypot(lm[4].x - lm[17].x, lm[4].y - lm[17].y)
    d3 = math.hypot(lm[3].x - lm[17].x, lm[3].y - lm[17].y)
    return d4 > d3 * 1.05


def classify_gesture(hand_landmarks):
    """对单只手分类，返回 (gesture, 五根手指伸直状态字符串)。"""
    lm = hand_landmarks
    thumb = _is_thumb_open(lm)
    index = _is_finger_extended(lm, 5, 6, 8)    # 食指
    middle = _is_finger_extended(lm, 9, 10, 12)  # 中指
    ring = _is_finger_extended(lm, 13, 14, 16)  # 无名指
    pinky = _is_finger_extended(lm, 17, 18, 20)  # 小指

    fingers_state = f"T{int(thumb)} I{int(index)} M{int(middle)} R{int(ring)} P{int(pinky)}"

    if thumb and index and middle and ring and pinky:
        gesture = GESTURE_OPEN          # 5 根手指全部伸直
    elif index and middle and not ring and not pinky:
        gesture = GESTURE_TWO           # 食指+中指伸直、无名指+小指蜷起（拇指状态不影响）
    elif not (index or middle or ring or pinky):
        gesture = GESTURE_FIST          # 4 指全部蜷起（拇指卷在拳上或伸出都算握拳）
    else:
        gesture = GESTURE_NONE
    return gesture, fingers_state


# 3. BLE 蓝牙发送（bleak，后台线程 + 独立 asyncio 事件循环）
class BluetoothSender:
    """通过 bleak 连接 DX-BT24 的 BLE 透传服务，用后台线程发送，避免阻塞 OpenCV 摄像头主循环。"""

    def __init__(self, device_key):
        self._key = (device_key or "").strip()
        self._write_uuids_lower = [u.lower() for u in BLE_WRITE_UUIDS]
        self._stop = threading.Event()
        self._loop = None
        self._thread = None
        self._client = None
        self._connected = False
        self._write_uuid = None
        self._response = True

        if not self._key:
            print("[BLE] 未指定设备（传入空串），跳过蓝牙发送（仅本地识别）", flush=True)
            return

        try:
            from bleak import BleakScanner, BleakClient
        except ImportError:
            print("[BLE] 未安装 bleak，请运行：pip install bleak", flush=True)
            print("[BLE] 仅本地识别，不做蓝牙发送。", flush=True)
            return
        self._BleakScanner = BleakScanner
        self._BleakClient = BleakClient

        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_loop, args=(self._loop,), daemon=True)
        self._thread.start()

    def _run_loop(self, loop):
        asyncio.set_event_loop(loop)
        loop.run_until_complete(self._ble_main())

    async def _ble_main(self):
        BleakScanner = self._BleakScanner
        BleakClient = self._BleakClient

        # 1) 扫描
        try:
            devices = await BleakScanner.discover(timeout=5.0)
        except Exception as e:
            print(f"[BLE] 扫描失败：{e}", flush=True)
            return
        if self._stop.is_set():
            return

        # 2) 匹配设备：优先 MAC 精确匹配，其次名称包含匹配
        key_lower = self._key.lower()
        device = None
        for d in devices:
            if d.address.lower() == key_lower:
                device = d
                break
        if device is None:
            for d in devices:
                if d.name and key_lower in d.name.lower():
                    device = d
                    break

        if device is None:
            print("[BLE] 未找到目标设备。扫描到的设备：", flush=True)
            for d in devices:
                if d.name:
                    print(f"  {d.name} ({d.address})", flush=True)
            return

        # 3) 连接
        client = BleakClient(device.address)
        try:
            await client.connect()
        except Exception as e:
            print(f"[BLE] 连接失败：{e}", flush=True)
            return
        if self._stop.is_set():
            await client.disconnect()
            return
        self._client = client

        # 4) 在 BLE_WRITE_UUIDS 中自动选取第一个存在的可写特征值
        write_uuid = None
        response = True
        for svc in client.services:
            for ch in svc.characteristics:
                if str(ch.uuid).lower() in self._write_uuids_lower:
                    props = ch.properties
                    if "write-without-response" in props:
                        write_uuid = ch.uuid
                        response = False
                        break
                    elif "write" in props:
                        write_uuid = ch.uuid
                        response = True
                        break
            if write_uuid:
                break

        if write_uuid is None:
            print("[BLE] 未找到可写特征值，服务特征列表如下：", flush=True)
            for svc in client.services:
                for ch in svc.characteristics:
                    print(f"  {ch.uuid}  props={ch.properties}", flush=True)
            await client.disconnect()
            self._client = None
            return

        self._write_uuid = write_uuid
        self._response = response
        self._connected = True
        name = device.name or "unnamed"
        print(f"[BLE] 已连接：{name} ({device.address})，写特征：{write_uuid}", flush=True)

        # 5) 保持事件循环运行，直到 close() 设置停止标志
        while not self._stop.is_set():
            await asyncio.sleep(0.5)

        # 清理：断开连接
        try:
            await client.disconnect()
        except Exception:
            pass
        self._connected = False
        self._client = None

    def send(self, code):
        """同步非阻塞：通过 run_coroutine_threadsafe 把写入任务投递到后台事件循环。"""
        if not self._connected or self._client is None:
            print("[BLE] 尚未连接，跳过发送", flush=True)
            return
        try:
            asyncio.run_coroutine_threadsafe(self._write_byte(code), self._loop)
            print(f"[BLE] 发送指令 0x{code:02X}", flush=True)
        except Exception as e:
            print(f"[BLE] 发送失败：{e}", flush=True)

    async def _write_byte(self, code):
        try:
            await self._client.write_gatt_char(self._write_uuid, bytes([code]), response=self._response)
        except Exception as e:
            print(f"[BLE] 发送失败：{e}", flush=True)

    def close(self):
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        if self._loop is not None and not self._loop.is_closed() and not self._loop.is_running():
            self._loop.close()


def draw_hand(image, hand_landmarks, gesture, fingers_state):
    """在画面上绘制骨架、关键点，并在左上角显示英文标签 + 五指状态。"""
    h, w, _ = image.shape
    for a, b in HAND_CONNECTIONS:
        ax, ay = int(hand_landmarks[a].x * w), int(hand_landmarks[a].y * h)
        bx, by = int(hand_landmarks[b].x * w), int(hand_landmarks[b].y * h)
        cv2.line(image, (ax, ay), (bx, by), (0, 255, 0), 2)
    for lm in hand_landmarks:
        cx, cy = int(lm.x * w), int(lm.y * h)
        cv2.circle(image, (cx, cy), 4, (0, 255, 0), -1)

    label = f"{GESTURE_LABELS[gesture]}  {fingers_state}"
    cv2.putText(image, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)


def main():
    # 命令行参数：BLE 设备名关键字或 MAC 地址；空字符串跳过蓝牙
    device_key = sys.argv[1] if len(sys.argv) > 1 else BLE_DEVICE_KEYWORD
    bt = BluetoothSender(device_key)

    # Windows 上用 DSHOW 后端更稳定（默认 MSMF 后端有时会卡在读帧导致“无响应”）
    cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(0)   # 回退默认后端
    if not cap.isOpened():
        print("无法打开摄像头")
        bt.close()
        landmarker.close()
        return

    start_time = time.monotonic()
    current_gesture = GESTURE_NONE   # 当前手势分类结果
    stable_counter = 0               # 连续同手势“真实识别帧”数（防抖）
    last_sent = GESTURE_NONE         # 上次已发送的手势（沿变化发送）
    frame_count = 0                  # 帧计数，用于隔帧推理
    last_ts = 0                      # 上次传给 detect_for_video 的时间戳
    results = None                   # 最近一次推理结果（跳过的帧复用绘制）

    try:
        while cap.isOpened():
            success, image = cap.read()
            if not success:
                print("无法获取摄像头画面")
                break

            image = cv2.resize(image, (480, 360))   # 固定处理分辨率，避免摄像头原生大图拖慢
            image = cv2.flip(image, 1)              # 水平翻转呈现镜像

            # 隔帧推理：每 DETECT_EVERY_N_FRAMES 帧做一次 MediaPipe 识别
            if frame_count % DETECT_EVERY_N_FRAMES == 0:
                rgb_image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
                mp_image = Image(image_format=ImageFormat.SRGB, data=rgb_image)
                # 视频模式要求严格递增的时间戳（毫秒）
                ts = int((time.monotonic() - start_time) * 1000)
                timestamp_ms = ts if ts > last_ts else last_ts + 1
                last_ts = timestamp_ms
                results = landmarker.detect_for_video(mp_image, timestamp_ms)

                # 只在真正执行推理的这一帧更新防抖 / 重置无手状态
                if results.hand_landmarks:
                    gesture, _ = classify_gesture(results.hand_landmarks[0])
                    if gesture == current_gesture:
                        stable_counter += 1
                    else:
                        current_gesture = gesture
                        stable_counter = 1
                else:
                    current_gesture = GESTURE_NONE
                    stable_counter = 0
                    last_sent = GESTURE_NONE
            frame_count += 1

            # 绘制（跳过的帧复用上一次结果，保证画面流畅）
            if results is not None and results.hand_landmarks:
                for hand_landmarks in results.hand_landmarks:
                    gesture, fingers_state = classify_gesture(hand_landmarks)
                    draw_hand(image, hand_landmarks, gesture, fingers_state)

            # 手势连续稳定 DEBOUNCE_FRAMES 帧且与上次发送的不同 → 通过 BLE 发送指令
            if (stable_counter >= DEBOUNCE_FRAMES
                    and current_gesture in GESTURE_CMDS
                    and current_gesture != last_sent):
                bt.send(GESTURE_CMDS[current_gesture])
                last_sent = current_gesture

            cv2.imshow('Hand Gesture Recognition', image)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('1'):          # 键盘直发测试
                bt.send(CMD_OPEN)
            elif key == ord('2'):
                bt.send(CMD_FIST)
            elif key == ord('3'):
                bt.send(CMD_TWO)
    finally:
        cap.release()
        cv2.destroyAllWindows()
        landmarker.close()
        bt.close()


if __name__ == "__main__":
    main()
