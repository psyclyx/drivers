# halos-watchdog

A synchronous hardware refresh operation, clock conversions and an
optional per-round liveness check. Linux references are
`include/linux/watchdog.h` and the IPI and userspace checks in
`drivers/soc/qcom/qcom_wdt_core.c`. The owner decides who must respond,
sends IPIs or heartbeat requests, and schedules each round. Use a
different token for each request and a single owner for the evidence.

T1 covers counter deadlines and missing CPU masks. T2 exercises failed
and duplicate refresh attempts. T3 proves that a ready round received
fresh replies from every required participant.
