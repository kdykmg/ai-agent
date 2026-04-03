import time
import tss_base
from mavlink_bridge import MAVLinkBridge
from typing import Dict, Any, List, Union

# 배터리 임계값
BATTERY_WARNING  = 0.30   # 30% 이하: 경고
BATTERY_CRITICAL = 0.20   # 20% 이하: 비상 착륙 (RTL)

# 비상 명령 rank — behavior에서 모든 다른 명령보다 우선
EMERGENCY_RANK = 10


class health_monitor:
    """
    배터리 상태 감시 모듈

    입력: 없음 (MAVLink 직접 구독)
    출력: movement
        rank=0  : 정상
        rank=10 : 비상 (배터리 임계값 이하) → behavior가 RTL 실행
    """

    def __init__(self, module_id: str, config: tss_base.TSS_Config,
                 module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.module_id = module_id
        self.ts        = tss_base.TransportService(module_id, config)
        self.out_conns = module_config.get('out_conn', [])
        self.mav       = MAVLinkBridge().connect()

    def run(self):
        time.sleep(5)
        while True:
            movement = self._check_battery()

            for conn in self.out_conns:
                if conn.output == 'movement':
                    success = self.ts.send_message(conn.conn_id, movement)
                    if not success:
                        print(f'[{self.module_id}] Failed to send movement')

            time.sleep(1)

    def _check_battery(self) -> dict:
        percent = self.mav.get_battery_percent()

        if percent is None:
            return {'rank': 0, 'emergency': False, 'battery': None}

        if percent <= BATTERY_CRITICAL:
            print(f'[{self.module_id}] CRITICAL battery {percent:.0%} → RTL')
            return {
                'rank':      EMERGENCY_RANK,
                'emergency': True,
                'action':    'rtl',
                'battery':   percent
            }

        if percent <= BATTERY_WARNING:
            print(f'[{self.module_id}] WARNING battery {percent:.0%}')

        return {'rank': 0, 'emergency': False, 'battery': percent}
