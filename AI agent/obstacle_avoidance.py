import time
import math
import tss_base
from typing import Dict, Any, List, Union, Optional, Tuple

# Potential Field 파라미터
K_ATT       = 1.0    # 인력 계수
K_REP       = 2.0    # 척력 계수
D_SAFE      = 5.0    # 장애물 영향 반경 (m) — 이 거리 안에서 척력 발생
STEP_SIZE   = 2.0    # 한 번에 이동할 최대 거리 (m)
ARRIVE_DIST = 1.0    # 목표 도달 판정 거리 (m)

# 위도/경도 ↔ 미터 변환
LAT_PER_M = 1.0 / 111320.0


def _gps_to_local(ref_lat: float, ref_lon: float,
                  lat: float, lon: float, alt: float,
                  ref_alt: float) -> Tuple[float, float, float]:
    """GPS → 기준점 기반 로컬 좌표계(m)로 변환. 반환: (north_m, east_m, up_m)"""
    cos_lat = math.cos(math.radians(ref_lat))
    north = (lat - ref_lat) * 111320.0
    east  = (lon - ref_lon) * 111320.0 * cos_lat
    up    = alt - ref_alt
    return north, east, up


def _local_to_gps(ref_lat: float, ref_lon: float, ref_alt: float,
                  north: float, east: float, up: float) -> Tuple[float, float, float]:
    """로컬 좌표계(m) → GPS로 변환"""
    cos_lat = math.cos(math.radians(ref_lat))
    lat = ref_lat + north / 111320.0
    lon = ref_lon + east  / (111320.0 * max(cos_lat, 1e-6))
    alt = ref_alt + up
    return lat, lon, alt


class obstacle_avoidance:
    """
    Potential Field 기반 장애물 회피 모듈

    입력:
        drone_pos    — 현재 드론 GPS 좌표 (gps_sensor → data_center)
        target_coord — 이동 목표 GPS 좌표 (navigation)
        obstacle_pos — 장애물 GPS 좌표 리스트 (obstacle_sensor)

    출력:
        adjusted_coord — 회피 경로가 반영된 최종 목표 GPS 좌표
            rank=1 : 장애물 없음 (원래 target_coord 그대로)
            rank=2 : 장애물 회피 중 (Potential Field 적용)
    """

    def __init__(self, module_id: str, config: tss_base.TSS_Config,
                 module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.module_id = module_id
        self.ts = tss_base.TransportService(module_id, config)
        self.in_conns  = module_config.get('in_conn',  [])
        self.out_conns = module_config.get('out_conn', [])

    def run(self):
        time.sleep(5)
        while True:
            drone_pos    = None
            target_coord = None
            obstacle_pos = None

            for conn in self.in_conns:
                if conn.input == 'drone_pos':
                    drone_pos    = self.ts.receive_message(conn.conn_id)
                elif conn.input == 'target_coord':
                    target_coord = self.ts.receive_message(conn.conn_id)
                elif conn.input == 'obstacle_pos':
                    obstacle_pos = self.ts.receive_message(conn.conn_id)

            adjusted = self._compute(drone_pos, target_coord, obstacle_pos)

            for conn in self.out_conns:
                if conn.output == 'adjusted_coord':
                    success = self.ts.send_message(conn.conn_id, adjusted)
                    if not success:
                        print(f'[{self.module_id}] Failed to send adjusted_coord')

            time.sleep(1)

    # -------------------------------------------------------------------------
    # Potential Field 계산
    # -------------------------------------------------------------------------

    def _compute(self, drone_pos, target_coord, obstacle_pos) -> Optional[dict]:
        if not drone_pos or not target_coord:
            return None

        obstacles = obstacle_pos if isinstance(obstacle_pos, list) else []

        ref_lat = drone_pos['lat']
        ref_lon = drone_pos['lon']
        ref_alt = drone_pos['alt']

        # 드론 로컬 좌표 (기준점이므로 항상 원점)
        d_n, d_e, d_u = 0.0, 0.0, 0.0

        # 목표 로컬 좌표
        g_n, g_e, g_u = _gps_to_local(
            ref_lat, ref_lon,
            target_coord['lat'], target_coord['lon'], target_coord['alt'],
            ref_alt
        )

        # 목표까지 거리
        dist_to_goal = math.sqrt(g_n**2 + g_e**2 + g_u**2)
        if dist_to_goal < ARRIVE_DIST:
            return self._make_result(target_coord, rank=1, avoiding=False)

        # 인력 벡터 (드론 → 목표 방향)
        f_n = K_ATT * (g_n - d_n)
        f_e = K_ATT * (g_e - d_e)
        f_u = K_ATT * (g_u - d_u)

        # 척력 벡터 (각 장애물로부터)
        avoiding = False
        for obs in obstacles:
            o_n, o_e, o_u = _gps_to_local(
                ref_lat, ref_lon,
                obs['lat'], obs['lon'], obs.get('alt', ref_alt),
                ref_alt
            )
            d_obs = math.sqrt((d_n - o_n)**2 + (d_e - o_e)**2 + (d_u - o_u)**2)
            if d_obs < D_SAFE and d_obs > 1e-6:
                avoiding = True
                # 척력 크기: k * (1/d - 1/d0) / d^2
                mag = K_REP * (1.0 / d_obs - 1.0 / D_SAFE) / (d_obs ** 2)
                f_n += mag * (d_n - o_n) / d_obs
                f_e += mag * (d_e - o_e) / d_obs
                f_u += mag * (d_u - o_u) / d_obs

        # 합력 방향으로 STEP_SIZE만큼 이동
        f_mag = math.sqrt(f_n**2 + f_e**2 + f_u**2)
        if f_mag < 1e-6:
            return self._make_result(target_coord, rank=1, avoiding=False)

        step = min(STEP_SIZE, dist_to_goal)
        new_n = d_n + (f_n / f_mag) * step
        new_e = d_e + (f_e / f_mag) * step
        new_u = d_u + (f_u / f_mag) * step

        new_lat, new_lon, new_alt = _local_to_gps(ref_lat, ref_lon, ref_alt,
                                                   new_n, new_e, new_u)

        rank = 2 if avoiding else 1
        return {
            'type': 'adjusted_coord',
            'lat':  new_lat,
            'lon':  new_lon,
            'alt':  new_alt,
            'rank': rank,
            'mode': target_coord.get('mode', 'waypoint'),
            'avoiding': avoiding
        }

    def _make_result(self, target_coord: dict, rank: int, avoiding: bool) -> dict:
        return {
            'type': 'adjusted_coord',
            'lat':  target_coord['lat'],
            'lon':  target_coord['lon'],
            'alt':  target_coord['alt'],
            'rank': rank,
            'mode': target_coord.get('mode', 'waypoint'),
            'avoiding': avoiding
        }
