# Simulated sample frames

Ground truth (robot base frame, mm / deg). Brick 200 x 100 x 80 mm, table z = 300 mm.

| file | flange pose at capture | brick top centres | yaw |
|---|---|---|---|
| 01_single_brick.npz | [550.0, -350.0, 830.0, 0.0, 180.0, 0.0] | [[560.0, -338.0, 380.0]] | [12.0] |
| 02_two_bricks.npz | [550.0, -350.0, 830.0, 0.0, 180.0, 0.0] | [[560.0, -338.0, 380.0], [545.0, -540.0, 380.0]] | [12.0, -25.0] |
| 03_cut_off_at_edge.npz | [550.0, -350.0, 830.0, 0.0, 180.0, 0.0] | [[560.0, -338.0, 380.0], [870.0, -380.0, 380.0]] | [5.0, 0.0] |
| 04_tilted_brick.npz | [550.0, -350.0, 830.0, 0.0, 180.0, 0.0] | [[569.68, -354.76, 377.62]] | [30.0] |
| 06_bricks_touching.npz | [550.0, -350.0, 830.0, 0.0, 180.0, 0.0] | [[560.0, -338.0, 380.0], [560.0, -237.0, 380.0]] | [0.0, 0.0] |
| 05_close_up.npz | [560.0, -300.0, 650.0, 0.0, 180.0, 0.0] | [[565.0, -335.0, 380.0]] | [-8.0] |

Camera mounting used: flange -> camera posx [0, -75, 60, 0, -90, 0] (same as config/calib_wrist.example.json).
