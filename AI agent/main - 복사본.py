# demo_b.py
import time
from typing import Any, Dict, Optional

def moduleB(module_id: str, config: Any, module_config: Dict[str, Any]) -> None:
    """
    moduleB: 중간 처리 모듈
    - in_conn 중 input=="topic1"에서 수신 대기
    - 수신하면 topic2로 변환해서 out_conn 중 output=="topic2"로 전송 후 종료
    """
    from __main__ import TransportService  # example_usage()가 __main__에서 실행된다는 가정

    ts = TransportService(module_id=module_id, config=config)

    in_conns = module_config.get("in_conn", [])
    out_conns = module_config.get("out_conn", [])

    topic1_in = next((c for c in in_conns if getattr(c, "input", None) == "topic1"), None)
    topic2_out = [c for c in out_conns if getattr(c, "output", None) == "topic2"]

    if topic1_in is None:
        print(f"[{module_id}] no in_conn for topic1 -> exit")
        return
    if not topic2_out:
        print(f"[{module_id}] no out_conn for topic2 -> exit")
        return

    # 최대 3초 정도 기다리며 poll(TransportService.receive_message는 내부 poll(1) 사용)
    start = time.time()
    received: Optional[Any] = None
    while time.time() - start < 3.0:
        received = ts.receive_message(topic1_in.conn_id)
        if received is not None:
            break
        # receive_message가 1초 poll 하므로 추가 sleep은 최소화
        time.sleep(0.01)

    if received is None:
        print(f"[{module_id}] timeout waiting topic1 -> exit")
        return

    print(f"[{module_id}] got topic1 via {topic1_in.conn_id}: {received}")

    new_payload = {
        "from": module_id,
        "topic": "topic2",
        "data": f"processed({received})"
    }

    for c in topic2_out:
        ok = ts.send_message(c.conn_id, new_payload)
        print(f"[{module_id}] send topic2 via {c.conn_id}: {ok}")

    time.sleep(0.2)
    print(f"[{module_id}] done.")
