# main code
import tss_base
from typing import Dict, List, Union, cast
from dataclasses import dataclass
from multiprocessing import Process
import importlib
import os

path = os.path.dirname(__file__)
os.chdir(path)


@dataclass
class register_module:
    conn_id: str
    input:   str
    output:  str


@dataclass
class Module_config:
    file_name: str
    id:        str
    input:     List[str]
    output:    List[str]


# ---------------------------------------------------------------------------
# 시나리오 정의
# ---------------------------------------------------------------------------

# 시나리오 1: Navigation — 단일 waypoint 이동
SCENARIO_NAVIGATION = [
    "gps_sensor",
    "data_center",
    "navigation",
    "obstacle_avoidance",
    "health_monitor",
    "behavior",
]

# 시나리오 2: 정찰 및 추적 — waypoint 이동 중 타겟 탐지 시 추적
SCENARIO_RECON = [
    "camera_sensor",
    "gps_sensor",
    "data_center",
    "obj_detection",
    "navigation",
    "obstacle_avoidance",
    "health_monitor",
    "behavior",
]

# 시나리오 3: Safe Recon — 정찰+추적 + 장애물 회피(Gazebo Transport) + 배터리 비상 착륙
SCENARIO_SAFE_RECON = [
    "camera_sensor",
    "gps_sensor",
    "obstacle_sensor",
    "data_center",
    "obj_detection",
    "navigation",
    "obstacle_avoidance",
    "health_monitor",
    "behavior",
]


# ---------------------------------------------------------------------------
# 전체 모듈 정의 (input/output 데이터 타입으로 연결 관계 자동 생성)
# ---------------------------------------------------------------------------

MODULE_DEFINITIONS: Dict[str, Module_config] = {
    # 센서
    "camera_sensor": Module_config(
        file_name="camera_sensor",
        id="camera_sensor",
        input=[],
        output=["video_frame_ori"],
    ),
    "IMU_sensor": Module_config(
        file_name="IMU_sensor",
        id="IMU_sensor",
        input=[],
        output=["IMU_data_ori"],
    ),
    "gps_sensor": Module_config(
        file_name="gps_sensor",
        id="gps_sensor",
        input=[],
        output=["drone_pos_ori"],
    ),
    # 데이터 허브
    "data_center": Module_config(
        file_name="data_center",
        id="data_center",
        input=["video_frame_ori", "IMU_data_ori", "drone_pos_ori"],
        output=["video_frame", "IMU_data", "drone_pos"],
    ),
    # 인식
    "obj_detection": Module_config(
        file_name="obj_detection",
        id="obj_detection",
        input=["video_frame"],
        output=["detection"],
    ),
    # 항법 (waypoint_nav + obj_tracking 통합)
    "navigation": Module_config(
        file_name="navigation",
        id="navigation",
        input=["detection", "drone_pos"],
        output=["target_coord"],
    ),
    # 장애물 좌표 공급 (Gazebo Transport)
    "obstacle_sensor": Module_config(
        file_name="obstacle_sensor",
        id="obstacle_sensor",
        input=[],
        output=["obstacle_pos"],
    ),
    # 장애물 회피 (Potential Field)
    "obstacle_avoidance": Module_config(
        file_name="obstacle_avoidance",
        id="obstacle_avoidance",
        input=["drone_pos", "target_coord", "obstacle_pos"],
        output=["adjusted_coord"],
    ),
    # 건강 감시
    "health_monitor": Module_config(
        file_name="health_monitor",
        id="health_monitor",
        input=[],
        output=["movement"],
    ),
    # 최종 행동 결정 (MAVSDK goto 호출)
    "behavior": Module_config(
        file_name="behavior",
        id="behavior",
        input=["adjusted_coord", "movement"],
        output=[],
    ),
    # 기존 모듈 (이전 시나리오 호환)
    "anomaly_detection": Module_config(
        file_name="anomaly_detection",
        id="anomaly_detection",
        input=["IMU_data"],
        output=["movement"],
    ),
}


# ---------------------------------------------------------------------------
# 프레임워크 코어 (변경 불필요)
# ---------------------------------------------------------------------------

def run_class_instance(module_file_name, module_id, config, module_config):
    module       = importlib.import_module(module_file_name)
    module_class = getattr(module, module_id)
    instance     = module_class(module_id, config, module_config)
    instance.run()


def create_agents(config: tss_base.TSS_Config,
                  module_register: Dict[str, Dict[str, Union[str, List[register_module]]]]) -> Dict[str, Process]:
    modules = {}
    for module_id, module_config in module_register.items():
        process = Process(
            target=run_class_instance,
            args=(module_config['file_name'], module_id, config, module_config)
        )
        modules[module_id] = process
    return modules


def generate(modules_to_run: List[str],
             config: tss_base.TSS_Config,
             module_definitions: Dict[str, Module_config],
             module_register: Dict[str, Dict[str, Union[str, List[register_module]]]]) -> Dict[str, Process]:

    selected = [module_definitions[mid] for mid in modules_to_run if mid in module_definitions]

    for mod in selected:
        module_register[mod.id] = {
            'file_name': mod.file_name,
            'in_conn':   [],
            'out_conn':  []
        }

    for src in selected:
        for out_data in src.output:
            for dst in selected:
                if src.id == dst.id:
                    continue
                for in_data in dst.input:
                    if out_data == in_data:
                        conn_id = tss_base.TransportService.create_connection(
                            src.id, dst.id, out_data, config
                        )
                        cast(List[register_module], module_register[src.id]['out_conn']).append(
                            register_module(conn_id=conn_id, input='', output=out_data)
                        )
                        cast(List[register_module], module_register[dst.id]['in_conn']).append(
                            register_module(conn_id=conn_id, input=in_data, output='')
                        )

    return create_agents(config, module_register)


# ---------------------------------------------------------------------------
# 실행 진입점 — modules_to_run으로 시나리오 선택
# ---------------------------------------------------------------------------

def example_usage():
    config          = tss_base.TSS_Config()
    module_register = {}

    # ↓ 실행할 시나리오 선택
    modules_to_run = SCENARIO_SAFE_RECON

    procs = generate(
        modules_to_run=modules_to_run,
        config=config,
        module_definitions=MODULE_DEFINITIONS,
        module_register=module_register,
    )

    for mid, p in procs.items():
        p.start()

    for mid, p in procs.items():
        p.join(timeout=60.0)
        if p.is_alive():
            print(f"[main] {mid} still alive → terminate")
            p.terminate()
            p.join()

    print("[main] done.")


if __name__ == "__main__":
    example_usage()
