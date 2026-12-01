# DIY ESP32 Hotplate Mod

An ESP32-S3 controller for a cheap generic ~$50 hotplate from Amazon (Soiiw 350 W, 100 × 100 mm, 110 V). It keeps the stock heating plate and thermocouple, and adds a 1.47" color screen, 3 buttons, reflow profiles, PID with autotune and Wi-Fi updates. Two custom boards: a control PCB and a power PCB.

![DIY Modified Reflow Hot Plate](docs/images/cover.jpg)

*Photo: composite of real shots of this hotplate (screen and board shot separately).*

![PCB preview (control + power boards)](https://github.com/user-attachments/assets/a2db4533-79bb-41f7-a2c2-90eab3b6dba0)

## Sponsors

- The PCBs were sponsored by the [EasyEDA Spark](https://oshwlab.com/loicdaigle31/diy-modified-hot-plate) program. The project is also on OSHWLab, where you can open the schematics and PCBs in the EasyEDA editor.
- The powder-coated sheet-metal enclosure was made by [Justway](https://justway.com/g/CLI9VI).

## Folder layout

| Folder | What's in it |
|---|---|
| `firmware/` | Arduino sketch (`Hotplate_Code`) and the TFT_eSPI display setup |
| `pcb/` | EasyEDA project, Gerbers and BOMs for both boards |
| `mechanical/` | Enclosure STEP files, technical drawings, front panel icons |
| `docs/images/` | Photos and renders |
| `releases/` | Compiled firmware |

## What's included

- EasyEDA project: [pcb/EasyEDA_Diy_Hotplate.epro2](pcb/EasyEDA_Diy_Hotplate.epro2)
- Gerbers: [pcb/Gerber/Control_PCB.zip](pcb/Gerber/Control_PCB.zip), [pcb/Gerber/Power_PCB.zip](pcb/Gerber/Power_PCB.zip)
- BOMs (with LCSC part numbers): [pcb/BOM/BOM_Control_PCB.csv](pcb/BOM/BOM_Control_PCB.csv), [pcb/BOM/BOM_Power_PCB.csv](pcb/BOM/BOM_Power_PCB.csv)
- Enclosure: [mechanical/Enclosure.step](mechanical/Enclosure.step) (the sheet-metal main enclosure), the front panel, buttons and display holder, and the full assembly in [mechanical/DIY Modified Hot Plate.step](mechanical/DIY%20Modified%20Hot%20Plate.step)
- Technical drawings for each part: [mechanical/drawings](mechanical/drawings)
- Front panel icons (SVG and DXF): [mechanical/Icons](mechanical/Icons)

## Safety

This project runs on 120 V mains and heats to 300 °C. Only build it if you're comfortable with mains wiring.

- Unplug it before opening the case, and let the plate cool down.
- Ground the metal enclosure to the ground pin of the power inlet.
- Use a genuine SSR. Fake "Fotek" SSRs are common and can fail shorted, which leaves the heater on at full power. This hotplate has no thermal fuse, so nothing else would cut it.
- Don't leave it running unattended.

The firmware turns the heater off on a thermocouple fault, above 300 °C, or if the plate doesn't warm up while heating. It sounds an alarm if the heater looks stuck on, but it can't cut the power if the SSR has failed shorted.

## Firmware

The sketch is in `firmware/Hotplate_Code`. The heater control (thermocouple, safety checks, PID, autotune, reflow profiles, buzzer) lives in the [HotplateCore](https://github.com/loic-daigle/HotplateCore) library. The sketch adds this board's screens, buttons, menu and Wi-Fi.

### 1. Board support
Install **esp32 by Espressif Systems, version 3.x** from the Boards Manager. Select **ESP32S3 Dev Module**.

### 2. Libraries
Install these from the Library Manager:
- **OpenMenuOS** (3.2.0 or newer)
- **TFT_eSPI**
- **Adafruit MAX31855 library**
- **[HotplateCore](https://github.com/loic-daigle/HotplateCore)** (1.2.0 or newer)

### 3. Display setup
TFT_eSPI reads its display settings from its own folder, not from the sketch.
1. Copy `firmware/TFT_eSPI_Setup/Setup_HotPlate_ST7789_S3.h` into `Documents/Arduino/libraries/TFT_eSPI/User_Setups/`.
2. In `Documents/Arduino/libraries/TFT_eSPI/User_Setup_Select.h`, comment out the active `#include` line and add:
   ```cpp
   #include <User_Setups/Setup_HotPlate_ST7789_S3.h>
   ```

If you skip this step, the sketch still compiles but the screen stays blank.

Updating TFT_eSPI overwrites `User_Setup_Select.h`, so repeat step 2 after each update.

### 4. Upload
Open `firmware/Hotplate_Code/Hotplate_Code.ino` and upload. The sketch uses about 1.16 MB of the 1.3 MB the default partition scheme allows. If a later change makes it too large, choose a bigger app partition under **Tools > Partition Scheme**.

Once the board is on Wi-Fi, you can also upload over the network: it appears under **Tools > Port** as `diy-hotplate`. Change `OTA_PASSWORD` in the sketch before you do this.

## License
This project is licensed under [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) (see [LICENSE](LICENSE)). You can build, modify and share it, as long as you credit me, don't sell it or anything made from it, and share your changes under the same license.

The Nunito font used for the screens is under the SIL Open Font License (`firmware/Hotplate_Code/Nunito-OFL.txt`).
