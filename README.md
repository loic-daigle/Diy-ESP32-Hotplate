# DIY ESP32 Hotplate Mod

This is my DIY ESP32 controller/mod for a cheap generic ~$50 hotplate from Amazon.  
Nothing fancy, just a straightforward project with two boards: a control PCB and a power PCB.

![PCB preview (control + power boards)](https://github.com/user-attachments/assets/a2db4533-79bb-41f7-a2c2-90eab3b6dba0)

## What’s included

- EasyEDA project file:  
  [PCB/EasyEDA_Diy_Hotplate.epro2](PCB/EasyEDA_Diy_Hotplate.epro2)
- Gerber files:
  - [PCB/Gerber/Control_PCB.zip](PCB/Gerber/Control_PCB.zip)
  - [PCB/Gerber/Power_PCB.zip](PCB/Gerber/Power_PCB.zip)
- BOM files:
  - [PCB/BOM/BOM_Control_PCB.csv](PCB/BOM/BOM_Control_PCB.csv)
  - [PCB/BOM/BOM_Power_PCB.csv](PCB/BOM/BOM_Power_PCB.csv)

## Safety note

This is a DIY mains-power project, so please double-check your wiring and power safety before building or testing.

## Firmware

The sketch is in `Code/Hotplate_Code`. The heater control (thermocouple, safety checks, PID, autotune, reflow profiles, buzzer) lives in the [HotplateCore](https://github.com/loic-daigle/HotplateCore) library. The sketch adds this board's screens, buttons, menu and Wi-Fi.

### 1. Board support
Install **esp32 by Espressif Systems, version 3.x** from the Boards Manager. Select **ESP32S3 Dev Module**.

### 2. Libraries
Install these from the Library Manager:
- **OpenMenuOS** (3.2.0 or newer)
- **TFT_eSPI**
- **ArduinoJson** (7.x)
- **Adafruit MAX31855 library**
- **[HotplateCore](https://github.com/loic-daigle/HotplateCore)** (1.2.0 or newer)

### 3. Display setup
TFT_eSPI reads its display settings from its own folder, not from the sketch.
1. Copy `Code/TFT_eSPI_Setup/Setup_HotPlate_ST7789_S3.h` into `Documents/Arduino/libraries/TFT_eSPI/User_Setups/`.
2. In `Documents/Arduino/libraries/TFT_eSPI/User_Setup_Select.h`, comment out the active `#include` line and add:
   ```cpp
   #include <User_Setups/Setup_HotPlate_ST7789_S3.h>
   ```

If you skip this step, the sketch still compiles but the screen stays blank.

Updating TFT_eSPI overwrites `User_Setup_Select.h`, so repeat step 2 after each update.

### 4. Upload
Open `Code/Hotplate_Code/Hotplate_Code.ino` and upload. The sketch uses about 1.29 MB, close to the 1.3 MB limit of the default partition scheme. If a later change makes it too large, choose a bigger app partition under **Tools > Partition Scheme**.

Once the board is on Wi-Fi, you can also upload over the network: it appears under **Tools > Port** as `diy-hotplate`. Change `OTA_PASSWORD` in the sketch before you do this.

## License
The Nunito font used for the screens is under the SIL Open Font License (`Code/Hotplate_Code/Nunito-OFL.txt`).
