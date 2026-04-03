import time
import tss_base


class data_center:
    def __init__(self, module_id, config, module_config) -> None:
        self.ts = tss_base.TransportService(module_id, config)
        self.out_conns = module_config.get('out_conn', [])
        self.in_conns = module_config.get('in_conn', [])
        self.module_id = module_id
        
    def run(self):
        time.sleep(5)
        max_iterations = 40
        iteration = 0
        while iteration < max_iterations:
            video_frame = ''
            IMU_data = ''
            drone_pos = ''
            for conn in self.in_conns:
                if conn.input == "video_frame_ori":
                    video_frame = self.ts.receive_message(conn.conn_id)
                elif conn.input == "IMU_data_ori":
                    IMU_data = self.ts.receive_message(conn.conn_id)
                elif conn.input == "drone_pos_ori":
                    drone_pos = self.ts.receive_message(conn.conn_id)
            for conn in self.out_conns:
                success = True
                if conn.output == "video_frame":
                    success = self.ts.send_message(conn.conn_id, video_frame)
                elif conn.output == "IMU_data":
                    success = self.ts.send_message(conn.conn_id, IMU_data)
                elif conn.output == "drone_pos":
                    success = self.ts.send_message(conn.conn_id, drone_pos)
                if not success:
                    print(f"[{self.module_id}] Failed to send data")
            iteration += 1
            time.sleep(1)
        