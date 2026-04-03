# object detection model's code
import time
import tss_base
import random
from typing import Dict, Any, List, Union
from ultralytics import YOLO
import os
import cv2
import numpy as np


class obj_detection:
    def __init__(self,module_id: str, config: tss_base.TSS_Config, module_config: Dict[str, Union[str, List[Any]]]) -> None:
        self.ts = tss_base.TransportService(module_id, config)
        self.out_conns = module_config.get('out_conn', [])
        self.in_conns = module_config.get('in_conn', [])
        self.model = YOLO('rand2.pt')
        self.module_id = module_id

    def run(self):
        time.sleep(5)
        max_iterations = 40
        iteration = 0
        period = 1
        while iteration < max_iterations:
            detection = {}
            start = time.perf_counter()
            for conn in self.in_conns:
                if conn.input == "video_frame":
                    frame_data = self.ts.receive_message(conn.conn_id)
                    if frame_data:
                        data = frame_data['data']
                        result = self.model.predict(data,iou=0.1,half=True,conf=0.3,verbose=False,device =0)
                        boxes = result[0].boxes.cpu().numpy()
                        num=boxes.cls.size
                        if num !=0:
                            detection ={
                                'type' : "detection",
                                'detection' : True,
                                'bbox' : []
                            }
                            classes = boxes.cls.astype(int)
                            xyxy=boxes.xyxy[:].astype(int)
                            for i in range(num):
                                bbox = xyxy[i].tolist() + [classes[i]]
                                detection['bbox'].append(bbox)
                        else :
                            detection ={
                                'type' : "detection",
                                'detection' : False,
                                'bbox' : [0, 0, 0, 0, 0]
                            }
            for conn in self.out_conns:
                if conn.output == "detection":
                    print(detection)
                    success = self.ts.send_message(conn.conn_id, detection)
                if success:
                    continue
                else:
                    print(f"[{self.module_id}] Failed to send detection")    
            iteration += 1
            elapsed = time.perf_counter() - start
            remaining = period - elapsed
            if remaining > 0:
                time.sleep(remaining)