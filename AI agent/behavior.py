import time
import tss_base
from mavlink_bridge import MAVLinkBridge
from typing import Dict, Any, List, Union, cast

TAKEOFF_ALT = 10.0   # 이륙 고도 (m)


class behavior:
    """
    최종 행동 결정 모듈

    입력:
        adjusted_coord — obstacle_avoidance 출력 (rank 포함 GPS 좌표)
        movement       — health_monitor 출력   (비상 명령)
    출력: 없음 (MAVSDK goto / RTL 직접 호출)

    우선순위: rank 높은 명령 채택
        rank=10 : 비상 (RTL)
        rank=2  : 장애물 회피 중
        rank=1  : 정상 이동 (waypoint / tracking)
        rank=0  : 대기
    """

    def __init__(self, module_id: str, config: tss_base.TSS_Config,
                 module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.module_id = module_id
        self.ts        = tss_base.TransportService(module_id, config)
        self.in_conns = cast(List[Any], module_config.get('in_conn', []))
        self.mav       = MAVLinkBridge().connect()
        self.mav.arm_and_takeoff(TAKEOFF_ALT)
        self._rtl_sent = False   # RTL 중복 전송 방지

    def run(self):
        time.sleep(5)
        while True:
            best = {'rank': 0}

            for conn in self.in_conns:
                if conn.input == 'adjusted_coord':
                    msg = self.ts.receive_message(conn.conn_id)
                    if msg and msg.get('rank', 0) > best['rank']:
                        best = msg
                elif conn.input == 'movement':
                    msg = self.ts.receive_message(conn.conn_id)
                    if msg and msg.get('rank', 0) > best['rank']:
                        best = msg

            self._execute(best)
            time.sleep(1)

    def _execute(self, cmd: dict):
        rank = cmd.get('rank', 0)

        # 비상: RTL
        if cmd.get('emergency'):
            if not self._rtl_sent:
                print(f'[{self.module_id}] EMERGENCY rank={rank} → RTL')
                self.mav.return_to_launch()
                self._rtl_sent = True
            return

        # 이동 명령 (rank >= 1, GPS 좌표 포함)
        if rank >= 1 and 'lat' in cmd:
            mode = cmd.get('mode', 'waypoint')
            print(f'[{self.module_id}] rank={rank} mode={mode} '
                  f'→ goto ({cmd["lat"]:.6f}, {cmd["lon"]:.6f}, {cmd["alt"]:.1f}m)')
            self.mav.goto(cmd['lat'], cmd['lon'], cmd['alt'])
            return

        # rank=0: 대기
        print(f'[{self.module_id}] rank=0 → hold')
