# Network-on-chip (`floo_router_multi`)

Self-contained FlooNoC-style multi-link 5×5 Network-on-Chip router RTL (`design.sv`) and verification testbench (`tb_multi.sv`) implemented on SKY130HD.

## FlooNoC Configuration Parameters

All architectural and link parameters are defined directly inside `design.sv`:

| Parameter / Feature | Configuration |
| :--- | :--- |
| **Top Module** | `floo_router_multi` |
| **Router Ports** | 5 (`Local`, `North`, `East`, `South`, `West`) |
| **Physical Links per Node** | 3 independent physical routers (`req`, `rsp`, `wide`) |
| **Virtual Channels** | 0 (separate physical links per traffic class) |
| **Link Payload Widths** | `NARROW_W = 64` (`req` and `rsp`), `WIDE_W = 512` (`wide`) |
| **Flit Widths (Payload + 13b Header)** | `NFW = 77` bits (`req`/`rsp`), `WFW = 525` bits (`wide`) |
| **Parallel Header Fields** | `dstX[3]`, `dstY[3]`, `srcID[6]`, `tail[1]` |
| **Input FIFO Depth** | `DEPTH = 2` (synchronous FIFO per input port) |
| **Routing & Arbitration** | Static XY (dimension-ordered) routing, wormhole locking, round-robin arbitration |
| **Handshaking & Pipelining** | `valid`/`ready` handshake, combinational crossbar (no internal pipeline stages) |
| **Total Top-Level I/O Pins** | **6,858 pins** (`clk_i`, `rst_ni`, `my_x_i[2:0]`, `my_y_i[2:0]`, and 5 bidirectional ports × 3 physical links) |

## Files
- `design.sv` — Complete synthesizable SystemVerilog RTL and FlooNoC parameter configuration.
- `tb_multi.sv` — Multi-link testbench for functional verification.
