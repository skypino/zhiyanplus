# Windows 侧构建与烧录（原生 ESP-IDF v6.0.1）

> 本工程原先由 PlatformIO（pioarduino `espressif32` + `framework-espidf 5.5.5`）驱动，
> 现已改为与 `E:\myproject\Zcode\ESP32-MO-idf` 同构的原生 ESP-IDF 工程：
> CMakeLists + `sdkconfig.defaults` + `partitions.csv` + `idf.py`，不再依赖 PIO。
> 旧的 PIO 入口与 sdkconfig 快照全部归档在 `legacy-pio/`（见文末回滚）。

---

## 1. 环境（与 ESP32-MO-idf 完全一致）

| 项 | 值 |
|---|---|
| IDF 版本 | **6.0.1** |
| `IDF_PATH` | `D:\ProgramFiles\ESP\v6.0.1\esp-idf` |
| `IDF_TOOLS_PATH` | `C:\Espressif\tools` |
| 工具链 | `xtensa-esp-elf 15.2.0_20251204` |
| Python | `C:\Espressif\tools\python\v6.0.1\venv` |
| 目标芯片 | `esp32s3`（N8R2，8 MB flash，无 PSRAM） |

## 2. 激活环境

**方式 A（推荐）**：PowerShell 里 source 安装器生成的 profile

```powershell
. C:\Espressif\tools\Microsoft.v6.0.1.PowerShell_profile.ps1
```

**方式 B**：cmd 里用 export 脚本

```cmd
call D:\ProgramFiles\ESP\v6.0.1\esp-idf\export.bat
```

**方式 C**：VS Code 里直接用 ESP-IDF 扩展（`.vscode/settings.json` 已指向同一个 IDF）。

自检：

```powershell
idf.py --version      # ESP-IDF v6.0.1
$env:IDF_PATH         # D:\ProgramFiles\ESP\v6.0.1\esp-idf
```

## 3. 构建

```powershell
cd E:\myproject\ESP32\zhiyan\zhiyan\firmware\handheld
idf.py build
```

换芯片/首次配置（本工程已经配好，一般不需要）：

```powershell
idf.py set-target esp32s3
```

产物：`build\vibe_handheld.bin`（app，必须 < 0x300000 = 3 MB）、
`build\bootloader\bootloader.bin`、`build\partition_table\partition-table.bin`。

## 4. 烧录与监视

```powershell
idf.py -p COM<N> flash monitor      # Ctrl+] 退出 monitor
```

## 5. 配置来源与注意事项

- **flash 8 MB / QIO / 80 MHz**：写在 `sdkconfig.defaults`（旧 PIO 靠
  `sdkconfig.flash.8mb` overlay，且从未生效过——那个文件里实际是 2 MB）。
  `partitions.csv` 需要 3.1 MB，2 MB 配置会直接报
  `Partitions tables ... does not fit in configured flash size`。
- **console = USB Serial/JTAG**：`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`（旧 PIO 用
  `build_flags = -DCONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=1`）。
- **`sdkconfig.defaults` 必须保持纯 ASCII**：中文 Windows 上 `idf.py` 用系统 ANSI
  代码页解子进程输出，非 ASCII 会让它抛 `UnicodeEncodeError`，看起来像工具链坏了。
- **驱动头文件**：IDF v5.4+ 把 `driver` 拆成 `esp_driver_*` 组件，
  `main/CMakeLists.txt` 已显式 `PRIV_REQUIRES esp_driver_gpio/ledc/i2s/spi`。
- **ESP-NOW 回调**：`esp_now_send_cb_t` 第一个参数在 5.3/6.0 各改过一次，
  `main/radio.c` 用 `ESP_IDF_VERSION` 三分支兼容。
  `CONFIG_ESPNOW_WIFI_STA_ENABLED` 在 6.0.1 里不存在，别再加。

## 6. 回滚到 PlatformIO

```cmd
cd E:\myproject\ESP32\zhiyan\zhiyan\firmware\handheld
move legacy-pio\platformio.ini .
move legacy-pio\sdkconfig.flash.8mb .
```

PIO 侧环境本身是好的（packages 目录已通过 `subst P:` 映射到无空格路径，见下方“环境备注”），
把 `legacy-pio\platformio.ini` 和 `legacy-pio\sdkconfig.flash_8mb` 移回根目录后，
`pio run -e flash_8mb` 即可构建（迁移前已实测 SUCCESS，产出 firmware.bin ≈1.28 MB）。

> 注意：`legacy-pio\sdkconfig.flash_8mb` 里其实是 **2 MB** 配置（PIO overlay 从未生效），
> 移回后若报 `Partitions tables ... does not fit`，把该文件里的
> `CONFIG_ESPTOOLPY_FLASHSIZE_2MB=y` 改成 `CONFIG_ESPTOOLPY_FLASHSIZE_8MB=y`、
> `CONFIG_ESPTOOLPY_FLASHSIZE="2MB"` 改成 `"8MB"`。

## 7. 环境备注（本机 PIO 装置的既有修复，与工程本身无关）

- 平台 `pioarduino espressif32@…55.3.311` 的 `espidf.py` 会在 framework 路径含空格时
  直接 `env.Exit(1)`（报 `Detected a whitespace character in project paths`）。
  packages 真实位置 `D:\Program Files (x86)\PlatformIO_Core\packages` 含空格，
  故用 `subst P:` 映射到无空格盘符，`PLATFORMIO_PACKAGES_DIR=P:\`。
- `subst` 不跨重启：`%APPDATA%\Microsoft\Windows\Start Menu\Programs\Startup\pio-subst.bat`
  会在登录时重建映射。
- `Path.resolve()` 会把 `P:\` 还原成真实路径，所以平台 `espidf.py` 里
  `FRAMEWORK_DIR_PATH = Path(_framework_pkg_dir)`（去掉了 `.resolve()`）这一行是**有意为之**。
- PIO core 会把 packages 里自装的 `tool-scons` 删掉（编译中途目录消失 →
  `ModuleNotFoundError: SCons.Tool.FortranCommon`），故用固定副本 `D:\pio-scons`
  + `PIO_SCONS_DIR` + `penv\Lib\site-packages\platformio\platform\_run.py` 里的一行 env 覆盖。
