import time
import math
import threading
import tss_base
from typing import Dict, Any, List, Union

# ── Gazebo Transport 임포트 (gz-harmonic 기준) ──────────────────────────────
try:
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    GZ_AVAILABLE = True
except ImportError:
    GZ_AVAILABLE = False
    print("[obstacle_sensor] WARNING: gz.transport not found → obstacle_pos 미발행")

# ── Gazebo 월드 설정 ──────────────────────────────────────────────────────────
WORLD_NAME   = "default"                    # make px4_sitl gz_x500_depth 기본 월드
POSE_TOPIC   = f"/world/{WORLD_NAME}/pose/info"

# ── PX4 SITL 기본 홈 위치 (Gazebo ENU 원점에 대응) ───────────────────────────
HOME_LAT = 47.398039859999997               # 위도 (deg)
HOME_LON =  8.545572540000000               # 경도 (deg)
HOME_ALT = 488.0                            # 고도 AMSL (m)

# ── 필터링 설정 ───────────────────────────────────────────────────────────────
# 드론 모델명 (pose 목록에서 제외)
DRONE_MODELS = {"x500_depth_0"}

# 장애물로 인식할 모델 이름 접두사 — 빈 set이면 드론·지형 제외 전체 인식
OBSTACLE_PREFIXES = {"box", "cylinder", "sphere", "obstacle", "wall"}

# 지형/배경 모델명 (항상 제외)
IGNORE_MODELS = {"ground_plane", "sun"}


def _enu_to_gps(east: float, north: float, up: float):
    """Gazebo ENU 월드 좌표(m) → GPS (lat, lon, alt_AMSL) 변환"""
    cos_lat = math.cos(math.radians(HOME_LAT))
    lat = HOME_LAT + north / 111320.0
    lon = HOME_LON + east  / (111320.0 * max(cos_lat, 1e-6))
    alt = HOME_ALT + up
    return lat, lon, alt


class obstacle_sensor:
    """
    Gazebo Transport 구독 기반 장애물 좌표 공급 모듈

    입력: 없음 (Gazebo /world/.../pose/info 직접 구독)
    출력: obstacle_pos
        → [{'lat':f, 'lon':f, 'alt':f, 'name':str}, ...]
    """

    def __init__(self, module_id: str, config: tss_base.TSS_Config,
                 module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.module_id  = module_id
        self.ts         = tss_base.TransportService(module_id, config)
        self.out_conns  = module_config.get('out_conn', [])
        self._obstacles: List[dict] = []
        self._lock      = threading.Lock()

        if GZ_AVAILABLE:
            self._node = Node()
            subscribed = self._node.subscribe(Pose_V, POSE_TOPIC, self._on_pose)
            if subscribed:
                print(f"[{self.module_id}] Subscribed to {POSE_TOPIC}")
            else:
                print(f"[{self.module_id}] WARNING: Failed to subscribe to {POSE_TOPIC}")

    # ── Gazebo 콜백 (별도 스레드) ───────────────────────────────────────────

    def _on_pose(self, msg: 'Pose_V') -> None:
        obstacles = []
        for pose in msg.pose:
            name = pose.name

            # 제외 목록
            if name in DRONE_MODELS or name in IGNORE_MODELS:
                continue

            # 장애물 접두사 필터 (빈 set이면 전체 허용)
            if OBSTACLE_PREFIXES and not any(name.startswith(p) for p in OBSTACLE_PREFIXES):
                continue

            east  = pose.position.x
            north = pose.position.y
            up    = pose.position.z
            lat, lon, alt = _enu_to_gps(east, north, up)

            obstacles.append({
                'lat':  lat,
                'lon':  lon,
                'alt':  alt,
                'name': name
            })

        with self._lock:
            self._obstacles = obstacles

    # ── TSS 발행 루프 ────────────────────────────────────────────────────────

    def run(self) -> None:
        time.sleep(5)
        while True:
            with self._lock:
                obstacle_data = self._obstacles.copy()

            for conn in self.out_conns:
                if conn.output == 'obstacle_pos':
                    success = self.ts.send_message(conn.conn_id, obstacle_data)
                    if not success:
                        print(f'[{self.module_id}] Failed to send obstacle_pos')

            time.sleep(0.2)   # 장애물 위치는 5Hz로 발행
