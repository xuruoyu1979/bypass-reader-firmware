# bypass-reader-firmware（Cardputer ADV 文件台）

Cardputer ADV 上的一个**只读+追加写**的 SD 卡“文件台”固件：

- 开机挂载 microSD（SPI，Cardputer ADV 引脚 CS=12/SCK=40/MISO=39/MOSI=14，GPIO5 拉高）
- 屏幕（1.14" ST7789V2）上列出 SD 卡文件，方向键移动、回车进入
- 对文件按回车进入编辑页：按 Esc 返回，回车把输入的一行**追加到文件末尾**
- 当前目录按右方向键：新建一个文件（只创建，不覆盖同名文件）
- **绝不格式化、不删除、不覆盖任何已有文件**（只用 `"ab"` / `"rb"` 打开）
- USB 只有 USB-Serial-JTAG 控制台（CDC），**没有 USB Mass Storage 接口**——
  主机侧不会把它识别为 U 盘/块设备，飞连这类按存储类管控的策略看不到存储设备

## 编译

```bash
. ~/esp/esp-idf-v5.5.3/export.sh
idf.py build
```

产物 app-only 镜像：`build/bypass_reader_fw.bin`（约 275 KB）。

## 安装（Launcher）

把 `build/bypass_reader_fw.bin` 拷到 SD 卡的 `/firmware/` 目录（用你现有的
`sd_bridge` + `sd_tool.py put`，不要格式化/删除卡上内容），然后在 Cardputer 上：

1. 开机按 Enter 进 Launcher
2. `SD` → 选 `bypass_reader_fw.bin` → Install

## 操作

| 键 | 作用 |
|---|---|
| `;`（上）/ `.`（下） | 选择文件 |
| `.` 等方向键对应 Cardputer 的 FN 组合键 | 见 M5Stack 键盘丝印 |
| Enter / 空格 | 目录=进入；文件=打开编辑页 |
| 编辑页输入字符 | 输入一行文本，回车追加到文件末尾 |
| 左方向键 | 返回上级目录 |
| 右方向键 | 当前目录新建文件（`new.txt`，只新建不覆盖） |

## 注意

- 卡必须是 FAT32/exFAT（ESP-IDF 的 FatFs）；卡若挂载失败屏幕底部会显示原因，不会做任何格式化。
- 这是 app-only 镜像，**不要**刷到 0x0（那是 Launcher 的位置）；由 Launcher 从 SD 安装。
