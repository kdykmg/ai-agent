import time
import tss_base
from typing import Dict, Any, List, Union

class IMU_sensor:
    def __init__(self, module_id: str, config: tss_base.TSS_Config, module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.module_id = module_id
        self.ts = tss_base.TransportService(module_id, config)
        self.out_conns = module_config.get('out_conn', [])
        
        self.IMU = [[0, 0, 0] for _ in range(10)] + [[1, 1, 1] for _ in range(30)]
    def run(self):
        time.sleep(5)
        iteration = 0
        max_iterations = 20
        for data in self.IMU:
            imu_data = {
                    'type' : 'IMU',
                    'data' : data
                }
            for conn in self.out_conns:
                if conn.output == "IMU_data_ori":
                    success = self.ts.send_message(conn.conn_id, imu_data)
                    if success:
                        continue
                    else:
                        print(f"[{self.module_id}] Failed to send IMU")
            time.sleep(1)
