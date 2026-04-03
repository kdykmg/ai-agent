import time
import tss_base
from mavlink_bridge import MAVLinkBridge
from typing import Dict, Any, List, Union


class gps_sensor:
    def __init__(self, module_id: str, config: tss_base.TSS_Config, module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.module_id = module_id
        self.ts = tss_base.TransportService(module_id, config)
        self.out_conns = module_config.get('out_conn', [])
        self.mav = MAVLinkBridge().connect()

    def run(self):
        time.sleep(5)
        while True:
            pos = self.mav.get_position()
            if pos:
                lat, lon, alt = pos
                drone_pos = {
                    'type': 'gps',
                    'lat': lat,
                    'lon': lon,
                    'alt': alt
                }
                for conn in self.out_conns:
                    if conn.output == 'drone_pos_ori':
                        success = self.ts.send_message(conn.conn_id, drone_pos)
                        if not success:
                            print(f'[{self.module_id}] Failed to send drone_pos')
            time.sleep(1)
