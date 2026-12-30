# config

每台主機的硬體設定。容器內的路徑是 `/workspace/config`。

| 檔案 | 產生方式 | 說明 |
|---|---|---|
| `hardware_map.<主機名稱>.json` | `identify_hardware --assign` / `--cameras` | 這台電腦的 CAN 和相機設定，每台一份，請 commit |
| `hardware_map.json` | 手動建立（可不用） | 當這台電腦沒有自己的設定檔時使用 |
| `gui_settings.<主機名稱>.json` | GUI 第三頁「儲存並套用」 | bypass、安全參數、夾爪參數，每台一份 |
| `99-u2d2.rules` | `setup_u2d2_udev` | 複製到主機的 `/etc/udev/rules.d/` |
| `99-openarm-can.rules` | `identify_hardware --udev` | 複製到主機的 `/etc/udev/rules.d/` |
