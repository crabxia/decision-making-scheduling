# Serial Protocol

All frames use little-endian task id.

Common fields:

```text中心-小车
HEAD | DEVICE | DEVICE_ID | MSG_TYPE | PAYLOAD... | CHECKSUM | TAIL
0xAA |        |           |          |            | sum      | 0x55
```

std::vector<uint8_t> frame = {
    0xAA,
    0x01,
    agv_id,
    0x02,
    cmd,
    target_state,
    task_lo,
    task_hi,
    cargo_num,
    speed,
    checksum,
    0x55
};

`CHECKSUM` is the low 8 bits of the sum from `DEVICE` through the last payload byte.

Device:

```text
0x01 = AGV
0x03 = SCHEDULER
```

Only AGV devices use this UART bus. The arm runs on the same platform as the scheduler and is controlled by the local `ArmController` module, not by UART.

Message type:

```text
0x01 = STATUS
0x02 = COMMAND
0x03 = ACK
0x04 = FAULT
0x05 = HEARTBEAT
```

## Scheduler -> AGV

Length: 12 bytes

```text
AA 01 agv_id 02 cmd target_state task_lo task_hi cargo_num speed checksum 55
```

Commands:

```text
0x01 = GO_LOAD
0x02 = GO_UNLOAD
0x03 = RETURN_HOME
0x04 = STOP
```

`speed` is `m/s * 100`. For example, `1.10m/s` is `110`.

## AGV -> Scheduler

Length: 13 bytes

```text
AA 01 agv_id 01 state task_lo task_hi cargo_num soc speed distance checksum 55
```

Fields:

```text
state    = AGVState value
soc      = battery percentage, 0-100
speed    = current speed * 100
distance = distance * 10
```

AGV states:

```text
0 = IDLE
1 = TO_LOAD
2 = WAIT_LOAD
3 = LOADING
4 = TO_UNLOAD
5 = WAIT_UNLOAD
6 = UNLOADING
7 = RETURN_HOME
```

Important transitions:

```text
WAIT_LOAD   -> scheduler queues arm LOAD
WAIT_UNLOAD -> scheduler queues arm UNLOAD
IDLE        -> scheduler clears the AGV task
```

## Arm Local Interface

The arm does not use this UART protocol. The scheduler calls:

```cpp
ArmController::startLoad(agv_id, task_id, cargo_num)
ArmController::startUnload(agv_id, task_id, cargo_num)
ArmController::pollEvents()
```

`pollEvents()` returns `LOAD_FINISH` or `UNLOAD_FINISH` events. When the scheduler receives `LOAD_FINISH`, it sends `GO_UNLOAD` to the AGV bus. When it receives `UNLOAD_FINISH`, it sends `RETURN_HOME` to the AGV bus.

## Port Config

Edit `serial_config.txt` before deployment:

```text
AGV_BUS=COM3
BAUD=115200
```
