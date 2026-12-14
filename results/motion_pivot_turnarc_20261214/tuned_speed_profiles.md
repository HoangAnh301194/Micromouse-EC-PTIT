# Bảng Hệ Số PID / FF / Motion Theo Từng Mode Vận Tốc (1500 RPM, 269 PPR)

## 1. Wheel Speed PID + Feedforward (Dùng chung cho Pivot & TurnArc trên sàn)
- `ks = 86.0 ‰`, `kv = 0.164 ‰/PPS`
- **Left:** `Kp = 4600`, `Ki = 35000`, `Kd = 35`
- **Right:** `Kp = 4961`, `Ki = 37745`, `Kd = 35`

## 2. Pivot 90° Modes
| Mode | Status | DONE | Mean ms | Min ms | Max |err| | Peak PPS | `cruise` | `accel` | `angle_kp` | `angle_kd` | `sync_kp` | `sync_max` |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `PIVOT_2500` | STABLE | 5/6 | 476.5 | 336 | 0.19° | 1624 | 2500 | 24000 | 30.0 | 1.5 | 9.5 | 260 |
| `PIVOT_3500` | STABLE | 5/6 | 579.5 | 525 | 0.27° | 1792 | 3500 | 34000 | 42.0 | 1.7 | 9.5 | 260 |
| `PIVOT_4500` | STABLE | 5/6 | 616.8 | 601 | 0.09° | 2366 | 4500 | 42000 | 56.0 | 2.13 | 9.5 | 260 |
| `PIVOT_5500` | STABLE | 6/6 | 616.7 | 517 | 0.34° | 1994 | 5500 | 48000 | 55.8 | 2.8 | 9.5 | 260 |
| `PIVOT_90_NO_OSC` | STABLE | 5/6 | 646.3 | 528 | 0.57° | 1449 | 5500 | 48000 | 28.9 | 2.45 | 9.5 | 260 |
| `PIVOT_180_NO_OSC` | STABLE | 6/6 | 832.3 | 711 | 0.52° | 2165 | 5500 | 48000 | 27.2 | 2.55 | 9.5 | 260 |

## 3. TurnArc SS90F Modes
| Mode | Status | DONE | Mean ms | Max |err| | Max dist | `speed` | `max_w` | `alpha` | `entry` | `exit` | `angle_kp` | `gyro_kp` | `heading_kp` |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `SS90F_550` | STABLE | 6/6 | 732.5 | 0.57° | 216.6 mm | 550 | 476.7 | 5050 | 8.0 | 2.0 | 11.0 | 0.95 | 14.0 |
| `SS90F_650` | STABLE | 6/6 | 723.2 | 1.13° | 221.5 mm | 650 | 563.4 | 5968 | 8.0 | 2.0 | 11.0 | 0.95 | 14.0 |
| `SS90F_750` | TRACTION_CEILING | - | - | - | - | - | - | - | - | - | - | - | - |
| `SS90F_450_baseline` | STABLE | 6/6 | 724.8 | 0.61° | 192.0 mm | 450 | 448.0 | 5370 | 2.0 | 2.0 | 11.5 | 0.9 | 14.0 |
