# object detection model's code

from ultralytics import YOLO
import os
import cv2
import numpy as np

class OBJ_DETECTION:
    def __init__(self) -> None:
        self.model = YOLO('/home/yeongheon/Downloads/rand2.pt')
        self.video = cv2.VideoCapture(0)
        self.dic=dict()
        self.count=1
        
    
    def detect_dic(self,box,fall):
        if not self.dic:
            self.dic[self.count] = np.array([box, 0, 0],dtype=object)
            self.count+=1
            return 0,0
        indices=list(self.dic.keys())
        coordinates=np.array([value[0] for value in self.dic.values()])
        distances = np.linalg.norm(coordinates - box, axis=1)
        min_index = indices[np.argmin(distances)]
        if np.min(distances)<50:
            self.dic[min_index][0] = box 
            self.dic[min_index][1] = max(min(self.dic[min_index][1] + (1 if fall else -1), 2), 0)
            self.dic[min_index][2] = max(self.dic[min_index][2] - 1, 0)
            return self.dic[min_index][1],min_index
        else:
            self.dic[self.count] = np.array([box, 0, 0],dtype=object)
            self.count+=1
            return 0,0
    
    def predict(self):
        find=[]
        while True:
            for value in self.dic.values():
                value[2]+=1
            success, frame = self.video.read()
            if not success:
                continue
            frame = np.split(frame, 2, axis=1)
            frame = cv2.resize(frame[0], (854, 480), interpolation=cv2.INTER_CUBIC)

            result = self.model.predict(frame,iou=0.1,half=True,conf=0.3,verbose=False,device =0)
            boxes = result[0].boxes.cpu().numpy()
            #new_result = result[0].plot()
            #cv2.imshow('',new_result)
            #cv2.waitKey(1)
            num=boxes.cls.size
            if num!=0:
                classes = boxes.cls.astype(int)
                xyxy=boxes.xyxy[:].astype(int)
                xywh=boxes.xywh[:,:2].astype(int)
                for i in range(num):
                    move_stack,min_index=self.detect_dic(xywh[i],classes[i])
                    if move_stack==2:
                        find.append([xywh[i][0], xywh[i][1],[min_index]])
            delet=[]
            for key,value in self.dic.items():
                if value[2]==30:
                    delet.append(key)
            for i in delet:
                del self.dic[i]
            if find!=[]:
                return find[0][0],find[0][1],find[0][2]
