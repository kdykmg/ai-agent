# mavlink_bridge.py
# MAVSDK 유틸리티 래퍼 - TSS 파이프라인 모듈이 아닌 공용 유틸리티
# gps_sensor, health_monitor, behavior 등 PX4 통신이 필요한 모듈에서 import하여 사용
#
# 전제: mavsdk_server가 PX4 SITL(udp://:14540)에 연결된 상태로 실행 중이어야 함
# 실행 방법: mavsdk_server -p 14540   (별도 터미널)

import asyncio
from mavsdk import System
from typing import Optional, Tuple

MAVSDK_SERVER = "localhost:50051"   # mavsdk_server gRPC 엔드포인트


class MAVLinkBridge:
    """
    MAVSDK 비동기 API의 동기 래퍼.
    각 모듈이 독립적으로 인스턴스를 생성하여 공유 mavsdk_server에 연결.
    """

    def __init__(self, mavsdk_server: str = MAVSDK_SERVER) -> None:
        self.mavsdk_server = mavsdk_server
        self._drone: Optional[System] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None

    def connect(self) -> 'MAVLinkBridge':
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        self._drone = self._loop.run_until_complete(self._connect())
        return self

    async def _connect(self) -> System:
        drone = System(mavsdk_server_address=self.mavsdk_server)
        await drone.connect()
        print(f"[MAVLink] Connecting to {self.mavsdk_server} ...")
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("[MAVLink] Connected to PX4.")
                break
        return drone

    # -------------------------------------------------------------------------
    # Flight commands
    # -------------------------------------------------------------------------

    def arm_and_takeoff(self, altitude_m: float = 5.0) -> None:
        self._loop.run_until_complete(self._arm_and_takeoff(altitude_m))

    async def _arm_and_takeoff(self, altitude_m: float) -> None:
        await self._drone.action.set_takeoff_altitude(altitude_m)
        await self._drone.action.arm()
        await self._drone.action.takeoff()

    def goto(self, lat: float, lon: float, alt_amsl: float, yaw_deg: float = 0.0) -> None:
        """지정 GPS 좌표로 이동 (MAVSDK goto_location)"""
        self._loop.run_until_complete(
            self._drone.action.goto_location(lat, lon, alt_amsl, yaw_deg)
        )

    def land(self) -> None:
        self._loop.run_until_complete(self._drone.action.land())

    def return_to_launch(self) -> None:
        """비상 착륙: 홈으로 복귀 후 착륙"""
        self._loop.run_until_complete(self._drone.action.return_to_launch())

    # -------------------------------------------------------------------------
    # Telemetry
    # -------------------------------------------------------------------------

    def get_position(self) -> Optional[Tuple[float, float, float]]:
        """현재 드론 위치 반환: (latitude_deg, longitude_deg, absolute_altitude_m)"""
        return self._loop.run_until_complete(self._get_position())

    async def _get_position(self) -> Optional[Tuple[float, float, float]]:
        async for pos in self._drone.telemetry.position():
            return pos.latitude_deg, pos.longitude_deg, pos.absolute_altitude_m

    def get_battery_percent(self) -> Optional[float]:
        """배터리 잔량 반환: 0.0 ~ 1.0"""
        return self._loop.run_until_complete(self._get_battery())

    async def _get_battery(self) -> Optional[float]:
        async for battery in self._drone.telemetry.battery():
            return battery.remaining_percent
