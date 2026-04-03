import time
import math
import tss_base
from typing import Dict, Any, List, Union

# gz_x500_depth 카메라 파라미터
IMG_W, IMG_H = 720, 480
HFOV_DEG = 87.0   # 수평 시야각
VFOV_DEG = 58.0   # 수직 시야각

# 위도/경도 1도 = 약 111320m (근사)
LAT_PER_M  = 1.0 / 111320.0
LON_PER_M  = 1.0 / 111320.0          # cos(lat) 보정은 _tracking_target에서 적용

# 단일 목적지 waypoint (PX4 SITL 기본 홈 기준 예시 — 실제 환경에 맞게 수정)
WAYPOINT = {
    'lat': 47.398039859999997,
    'lon':  8.545572540000000,
    'alt': 10.0
}


class navigation:
    """
    waypoint_nav + obj_tracking 통합 모듈

    입력:
        detection  — obj_detection 결과
        drone_pos  — 현재 드론 GPS 좌표
    출력:
        target_coord — 이동 목표 GPS 좌표
            mode='waypoint' : 탐지 없음, 설정된 waypoint로 이동
            mode='tracking' : 탐지 있음, 타겟 방향으로 이동
    """

    def __init__(self, module_id: str, config: tss_base.TSS_Config,
                 module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.module_id = module_id
        self.ts = tss_base.TransportService(module_id, config)
        self.in_conns  = module_config.get('in_conn',  [])
        self.out_conns = module_config.get('out_conn', [])
        self.waypoint  = WAYPOINT.copy()

    def run(self):
        time.sleep(5)
        while True:
            detection = None
            drone_pos = None

            for conn in self.in_conns:
                if conn.input == 'detection':
                    detection = self.ts.receive_message(conn.conn_id)
                elif conn.input == 'drone_pos':
                    drone_pos = self.ts.receive_message(conn.conn_id)

            target_coord = self._compute_target(detection, drone_pos)

            for conn in self.out_conns:
                if conn.output == 'target_coord':
                    success = self.ts.send_message(conn.conn_id, target_coord)
                    if not success:
                        print(f'[{self.module_id}] Failed to send target_coord')

            time.sleep(1)

    # -------------------------------------------------------------------------
    # 내부 로직
    # -------------------------------------------------------------------------

    def _compute_target(self, detection, drone_pos) -> dict:
        if detection and detection.get('detection') and drone_pos:
            return self._tracking_target(detection, drone_pos)
        return self._waypoint_target()

    def _waypoint_target(self) -> dict:
        return {
            'type': 'target_coord',
            'lat':  self.waypoint['lat'],
            'lon':  self.waypoint['lon'],
            'alt':  self.waypoint['alt'],
            'mode': 'waypoint'
        }

    def _tracking_target(self, detection, drone_pos) -> dict:
        """
        bbox 픽셀 오프셋 → GPS 오프셋으로 변환하여 타겟 좌표 계산
        """
        bbox   = detection['bbox'][0]          # 첫 번째 탐지 객체 사용
        box_cx = (bbox[0] + bbox[2]) / 2.0
        box_cy = (bbox[1] + bbox[3]) / 2.0

        # 이미지 중심 대비 정규화 오프셋 (-0.5 ~ 0.5)
        norm_x = (box_cx - IMG_W / 2.0) / IMG_W   # 양수: 오른쪽
        norm_y = (box_cy - IMG_H / 2.0) / IMG_H   # 양수: 아래(후방)

        # 정규화 오프셋 → 시야각 기반 실제 각도
        angle_x_deg = norm_x * HFOV_DEG
        angle_y_deg = norm_y * VFOV_DEG

        # 각도 → 드론 고도 기준 수평 거리(m)
        alt = drone_pos['alt']
        delta_lon_m =  alt * math.tan(math.radians(angle_x_deg))
        delta_lat_m = -alt * math.tan(math.radians(angle_y_deg))  # 아래=후방 반전

        # 위도에 따른 경도 보정
        cos_lat = math.cos(math.radians(drone_pos['lat']))

        lat = drone_pos['lat'] + delta_lat_m * LAT_PER_M
        lon = drone_pos['lon'] + delta_lon_m * LON_PER_M / max(cos_lat, 1e-6)

        return {
            'type': 'target_coord',
            'lat':  lat,
            'lon':  lon,
            'alt':  alt,
            'mode': 'tracking'
        }
