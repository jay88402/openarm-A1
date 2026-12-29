# ros2_ws/config —— 每台主機的硬體設定

容器內路徑 `/workspace/config`（`docker/*/run.sh` 設定 `OPENARM_CONFIG_DIR` 指向這裡）。

| 檔案 | 由誰產生 | 說明 |
|---|---|---|
| `hardware_map.<主機名稱>.json` | `identify_hardware --assign / --cameras` | 這台電腦的 CAN 左右、三台相機對應。**每台一份，請 commit** |
| `hardware_map.json` | 手動（選用） | 共用對應：本機沒有專用檔時才讀。只放「靠序號比對」的項目，任何一台都適用 |
| `99-u2d2.rules` | `setup_u2d2_udev`（在容器內跑時） | 要到**主機**上 `sudo cp` 到 `/etc/udev/rules.d/` |
| `99-openarm-can.rules` | `identify_hardware --udev` | 同上，裝在主機 |

為什麼不放在程式旁邊：用 `ros2 run` 時程式在 `install/` 或 `build/` 底下，重新
`colcon build` 就會被蓋掉；放這裡則跟著 git 走、多台電腦共用 repo 也不會互相覆蓋。
