import time
import tss_base
from typing import Dict, Any, List, Union
import cv2

class camera_sensor:
    def __init__(self, module_id: str, config: tss_base.TSS_Config, module_config: Dict[str, Union[str, List[Any]]]) -> None:
        vid_path = 'test.mp4'
        self.module_id = module_id
        self.video = cv2.VideoCapture(vid_path)
        self.ts = tss_base.TransportService(module_id, config)
        self.out_conns = module_config.get('out_conn', [])
        
    def run(self):
        time.sleep(5)
        iteration = 0
        max_iterations = 60
        while iteration < max_iterations: 
            for _ in range(5):
                ret, frame = self.video.read()
            ret, frame = self.video.read()
            if ret:
                img = cv2.resize(frame, (720, 480), interpolation=cv2.INTER_LINEAR)
                cv2.imshow('',img)
                cv2.waitKey(1)
                video_frame = {
                        'timestamp': time.time(),
                        'type' : 'carmera',
                        'data' : img
                    }
                for conn in self.out_conns:
                    success = self.ts.send_message(conn.conn_id, video_frame)
                    if success:
                        continue
                    else:
                        print(f"[{self.module_id}] Failed to send video")
            iteration += 1
            time.sleep(1)