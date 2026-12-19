# TwinTap inter-board protocol v1 (simulation only)

Keep the external 5 V motor supply disconnected. No real positions are
tracked. Each board simulates one signed coordinate. Nothing in this build
can drive coils, home, lift, or probe. The laptop planner is unchanged.

## Wire format

UART1 at 115200 8N1 uses 30 bytes per line. There are no separators.

| Byte offsets | Meaning |
| --- | --- |
| 0 | One ASCII message type |
| 1 through 8 | Session, eight uppercase hex digits |
| 9 through 16 | Sequence, eight uppercase hex digits |
| 17 through 24 | Signed 32-bit value in two's complement, eight uppercase hex digits |
| 25 through 28 | CRC-16/CCITT-FALSE of bytes 0 through 24, four uppercase hex digits |
| 29 | LF |

CRC polynomial 0x1021, initial 0xFFFF, no reflection or final XOR.
A raw exclamation mark anywhere preempts the current input batch and trips
STOP without a CRC or a sequence. Corruption can therefore cause a safe
stop. Other malformed frames are discarded through LF and counted. There
is no retransmission of a relative move.

| Type | Meaning of value |
| --- | --- |
| H | Master poll, zero |
| S | Slave state, matching poll sequence |
| A | Explicit virtual arm, zero |
| M | Relative virtual delta from -200 to +200, excluding zero |
| K | ACK, echoes the accepted delta or zero for arm |
| D | DONE, resulting simulated coordinate |
| E | ERR, fault number |

A sends STOP on startup, then polls every 100 ms. Session zero discovers B
without arming. B chooses a nonzero boot token and changes it on STOP or
expiry. A uses increasing, nonzero request IDs, including polls. A new
session invalidates earlier requests. A stale or duplicate command cannot
repeat a move. A stale response cannot acknowledge a different request.
The boot token and CRC provide no authentication. Token collisions remain
possible after a reset. This protocol is for a wired mock test only.

## Operator controls

The temporary master USB console is separate from the reference host API.
Send ASCII lines terminated by CR or LF. Send raw controls without a newline.

| Input | Behavior |
| --- | --- |
| STATUS | Print simulation state and counters |
| SIM ARM | Explicitly zero and arm virtual coordinates after peer discovery |
| SIM +50 or SIM -50 | Queue one bounded virtual move when ready |
| ~ | Host heartbeat, send every 250 to 300 ms from arm through idle |
| ! | Priority STOP on either USB port |
| M112 | Master line-based STOP |

Both sides advance one simulated step per 10 ms within +/-10000. B begins
on acceptance. A begins only with a matching ACK and reports SIM DONE only
after both its own coordinate and B's DONE match the target. The console
prints state changes and periodic status. valid=0 invalidates the coordinate.
An ERR REJECTED console message means the request was refused locally.

## Deadlines and recovery

| Event | Deadline |
| --- | --- |
| Matching ACK | 250 ms after issue |
| Peer heartbeat | 500 ms |
| USB heartbeat | 1000 ms while armed, including idle |
| Both completions | 2500 ms from move issue |

Faults invalidate the simulation and latch until an explicit SIM ARM.
Restoring communication only enables discovery. A STOP sent over a broken
wire might never arrive, so B also expires its lease locally. On startup
B can show FAULT 1 from A's initial STOP. This is expected. State numbers
0 through 5 mean SAFE, ARMING, READY, WAIT_ACK, RUNNING and FAULT.

| Fault | Meaning |
| --- | --- |
| 0 | No fault |
| 1 | STOP |
| 2 | Peer heartbeat lost |
| 3 | Host heartbeat lost |
| 4 | ACK deadline |
| 5 | Completion deadline |
| 6 | Session changed or invalid |
| 7 | Stale request or sequence exhausted |
| 8 | Busy |
| 9 | Not armed |
| 10 | Range violation |
| 11 | Inconsistent response |
| 12 | UART API error |

No software STOP replaces the physical motor power cutoff. Before any real
axis work, establish physical references and obtain separate authorization.
