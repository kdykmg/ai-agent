import time
import tss_base
from typing import Dict, Any, List, Union


class anomaly_detection:
    def __init__(self, module_id: str, config: tss_base.TSS_Config, module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.ts = tss_base.TransportService(module_id, config)
        self.out_conns = module_config.get('out_conn', [])
        self.in_conns = module_config.get('in_conn', [])
        self.module_id = module_id
        
    def run(self):
        time.sleep(5)
        max_iterations = 40
        iteration = 0
        while iteration < max_iterations:
            movement = {}
            for conn in self.in_conns:
                if conn.input == "IMU_data":
                    imu_data = self.ts.receive_message(conn.conn_id)
                    if imu_data:
                        
                        data = imu_data['data']
                        print("IMU: ", data)
                        if data == [0, 0, 0]:
                            movement = {
                                'rank' : 0,
                                'movement' : [0, 0, 0, 0]
                            }
                        else:
                            movement = {
                                'rank' : 3,
                                'movement' : [0, 0, -10, 10]
                            }
            for conn in self.out_conns:
                if conn.output == "movement":
                    success = self.ts.send_message(conn.conn_id, movement)
                    if success:
                        continue
                    else:
                        print(f"[{self.module_id}] Failed to send ano")
            iteration += 1
            time.sleep(1)
