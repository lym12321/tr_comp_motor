### components::motor

每台电机只调用一次 `init()`，实例常驻至复位。同一总线上的反馈 ID 须唯一。

| 电机 | 头文件 | 控制帧发送 | 使用约定 |
| --- | --- | --- | --- |
| 大疆 GM6020、M3508、M2006 | [motor/dji.h](include/motor/dji.h) | 每 1 ms | `timeout_ms` 默认关闭（`-1`），首帧超时从 `init()` 计时 |
| 达妙 | [motor/dm.h](include/motor/dm.h) | 每次 `control()` | `slave_id` 取 0x00–0x0F，MIT 量化后 Kp 非零时 Kd 须非零 |
| 葛老板直流电机电调 | [motor/gyj.h](include/motor/gyj.h) | 每 5 ms | 切换模式清零输出，首次启用失败重试 `enable()` |

用 `state()` 读取反馈。DJI 和 GYJ 用 `update()` 更新输出，`disable()` 保留反馈，`clear()` 重置输出和反馈。
