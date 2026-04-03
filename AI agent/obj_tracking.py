# object tracking model's code
import time
import tss_base
from typing import Dict, Any, List, Union


class obj_tracking:
    def __init__(self, module_id: str, config: tss_base.TSS_Config, module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.module_id = module_id
        self.ts = tss_base.TransportService(module_id, config)
        self.out_conns = module_config.get('out_conn', [])
        self.in_conns = module_config.get('in_conn', [])
        
    def run(self):
        time.sleep(5)
        max_iterations = 40
        iteration = 0
        while iteration < max_iterations:
            movement = {}
            for conn in self.in_conns:
                if conn.input == "detection":
                    detection_data = self.ts.receive_message(conn.conn_id)
                    if detection_data:
                        if detection_data["detection"] :
                            bbox = detection_data['bbox']
                            center_x, center_y = 320, 240
                            box_x = (bbox[0][0] + bbox[0][2]) // 2
                            box_y = (bbox[0][1] + bbox[0][3]) // 2
                            move_x = box_x - center_x
                            move_y = box_y - center_y
                            movement = {
                                'rank' : 2,
                                'movement' : [move_x, move_y, 0, 10]
                            }
                        else:
                            movement = {
                                'rank' : 0,
                                'movement' : [0, 0, 0, 0]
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