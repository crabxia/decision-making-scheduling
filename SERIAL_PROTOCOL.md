# Serial Protocol

## System Topology

The scheduler runs as the A39C master. AGV1, AGV2, and AGV3 are A39C slave nodes on one UART/RS485 bus.

The arm runs on the same platform as the scheduler. It is controlled by the local `ArmController` module, not by this UART bus.

## Scheduler -> AGV

Master-to-slave command frame length: 6 bytes.

```text
group addr 0xA5 cmd speed 0xFF
```

AGV slave mapping:

```text
AGV1 -> group 0x02, address 0x02
AGV2 -> group 0x03, address 0x03
AGV3 -> group 0x04, address 0x04
```

Command values:

```text
0x01 = GO_LOAD
0x02 = GO_UNLOAD
0x03 = RETURN_HOME
0x04 = STOP
```

`speed` is encoded as `m/s * 100`. For example, `1.10m/s` is `110`, which is `0x6E`.

Examples:

```text
AGV1 GO_LOAD at 1.10m/s     -> 02 02 A5 01 6E FF
AGV2 GO_UNLOAD at 1.00m/s   -> 03 03 A5 02 64 FF
AGV3 RETURN_HOME at 0.80m/s -> 04 04 A5 03 50 FF
```

Only `cmd` and `speed` are sent as command payload. The `group` and `addr` bytes are A39C master-slave routing bytes. Task id, cargo number, and target state are maintained by the scheduler.

## AGV -> Scheduler

AGV-to-scheduler frames use `0xA5` as frame head and `0xFF` as frame tail.

### Status Report

Status report frame length: 12 bytes.

```text
A5 agv_id 00 voltage distance FF
```

Fields:

```text
A5       = frame head
agv_id   = 1, 2, or 3
00       = message type, status report
voltage  = 4-byte little-endian float, 0-5V
distance = 4-byte little-endian float, distance to the arm
FF       = frame tail
```

The scheduler converts voltage to SOC linearly:

```text
SOC = voltage / 5.0 * 100%
```

For example, `4.0V` is converted to `80%`.

### Node Command Finish

Node command finish frame length: 5 bytes.

```text
A5 agv_id 01 finish_code FF
```

Fields:

```text
A5          = frame head
agv_id      = 1, 2, or 3
01          = message type, node command finish
finish_code = completed node command
FF          = frame tail
```

Finish codes:

```text
0 = arrived at load point, scheduler switches AGV to WAIT_LOAD
1 = arrived at unload point, scheduler switches AGV to WAIT_UNLOAD
2 = returned home, scheduler switches AGV to IDLE
```

The AGV should send status reports periodically, and send a node command finish frame immediately when it reaches the load point, reaches the unload point, or returns home.

## Arm Local Interface

The arm does not use this UART protocol. The scheduler calls the local controller directly:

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
BAUD=9600
DTR=0
RTS=0
TX_GAP_MS=50
```
