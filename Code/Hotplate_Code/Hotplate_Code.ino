// DIY Modified Reflow Hot Plate, built on the HotplateCore library.
//
// The heater, thermocouple, safety checks, PID, autotune, profiles, buzzer and the
// pid/ff/autotune/upload/stop serial commands all live in HotplateCore
// (https://github.com/loic-daigle/HotplateCore). This sketch keeps what is specific to
// this board: pins, screens, buttons, menu, settings and Wi-Fi.
// Changing the library changes every board that uses it: see its CHANGELOG.md.
// Build steps and the full list of libraries are in the README at the repo root.
//
// DISPLAY SETUP: TFT_eSPI picks its display config globally, for every sketch.
// Copy Code/TFT_eSPI_Setup/Setup_HotPlate_ST7789_S3.h into
// Documents/Arduino/libraries/TFT_eSPI/User_Setups/, then make
// TFT_eSPI/User_Setup_Select.h include <User_Setups/Setup_HotPlate_ST7789_S3.h>
// (ESP32-S3 + ST7789 172x320).
// The OpenHotplate board uses Setup_HotPlate_ST7735.h instead. With the wrong one the
// sketch still compiles, but the screen stays blank.

#include <OpenMenuOS.h>
#include "images.h"
#include "font_nunito_temp.h"
#include "font_nunito_menu.h"
#include "font_nunito_large.h" // 24 px menu / 20 px text, sized for this 320x172 display
#include "menu_icons_32.h"    // Smooth 32x32 menu icons for this display
#include <ArduinoJson.h>
#include <Preferences.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <WiFiClientSecure.h>
#include <ArduinoOTA.h>
#include <HotplateCore.h>

// -------------------- Board pins --------------------
const int HEATER_PIN = 8;       // SSR net: gate of Q1, HIGH = heater on
const int THERMO_CLK = 18;      // MAXSCK, separate from the display's SCK on IO36
const int THERMO_CS = 13;       // MAXCS
const int THERMO_DO = 37;       // MISO
const int BUZZER_PIN = 7;
const int BUZZER_TONE_HZ = 4500; // BUZZER1 (passive) is loudest here: measured on this board (rated 4 kHz)

// Create an instance of the OpenMenuOS class with button and display pins
OpenMenuOS menu(6, 4, 5); // btn_up, btn_down, btn_sel

MenuScreen mainMenu("Main Menu");
CustomScreen reflowScreen;
CustomScreen heatScreen;
CustomScreen profilesScreen;
MenuScreen profilesMenu("Profile Menu");
CustomScreen calibrationScreen;

HotplateCore hotplate;

WiFiClient client;
HTTPClient http;
Preferences prefs; // This sketch's own settings (Wi-Fi, last profile...). The library has its own.
bool prefsOk = false;

const float currentVersion = 1.00;
float availableVersion;
bool updateAvailable = false;

// WiFi credentials
String ssid1, password1, ssid2, password2;
bool wifiRetryNow = true;
unsigned long lastWifiAttemptMs = 0;
const unsigned long WIFI_RETRY_MS = 60000;
bool wifiWasConnected = false;

// Upload from the Arduino IDE over Wi-Fi: once the board is on Wi-Fi, it shows up in
// Tools > Port as a network port named OTA_HOSTNAME. Uploads are only accepted while the
// heater is idle. The IDE asks for OTA_PASSWORD: change it ("" = no password, anyone on
// the network could then flash this board).
const char *OTA_HOSTNAME = "diy-hotplate";
const char *OTA_PASSWORD = "hotplate";
bool otaStarted = false;

SettingsScreen *settingsScreen = nullptr;

// Button state for click / hold-to-repeat
struct HeatButton
{
  unsigned long pressStart = 0;
  unsigned long lastRepeat = 0;
  bool wasPressed = false;
  bool longPressActive = false;
};
HeatButton heatUpButton;
HeatButton heatDownButton;
int up_button_clicked = 0;

const int HOT_WARNING_TEMP = 50; // Main menu shows a HOT badge above this

int heatSetpoint = 100; // Manual heat target
int selectedReflowProfile = 0;
int last_profile = 0;

// The press that aborts an autotune shouldn't also start something
unsigned long autotuneAbortMs = 0;

// Short message shown on the status line of the Reflow/Heat screens
String statusMessage;
unsigned long statusUntilMs = 0;
// -------------------- Calibration screen (autotune wizard) --------------------
enum CalPage
{
  CalIntro,
  CalPrep,
  CalChoose,
  CalRunning,
  CalResult
};
CalPage calPage = CalIntro;
int calSetpoint = 150;
HeatButton calUpButton;
HeatButton calDownButton;
String calError;
unsigned long calErrorUntilMs = 0;

// The custom screens are laid out on a 160x80 grid and drawn at twice that size on
// the 320x172 panel. The 12 spare rows are split above and below the layout.
const int UI_SCALE = 2;
const int UI_Y_OFFSET = 6;
const int UI_TEMP_X = 21 * UI_SCALE; // Leaves room for two 3-digit temperatures on the Heat screen

// The large temperature digits are rendered into this sprite, then copied at UI_SCALE
TFT_eSprite tempTextSprite(&tft);
bool tempFontLoaded = false;
int tempSpriteWidth = 0;
int tempSpriteHeight = 0;

// Keep every type above this point: the Arduino IDE inserts its generated
// function prototypes just before the first function in the sketch.
static inline int uiX(int x) { return x * UI_SCALE; }
static inline int uiY(int y) { return y * UI_SCALE + UI_Y_OFFSET; }

bool recentlyAborted() { return millis() - autotuneAbortMs < 1500; }

// -------------------- Messages from the library --------------------
void setStatus(const String &message, unsigned long durationMs)
{
  statusMessage = message;
  statusUntilMs = millis() + durationMs;
}

// The library already beeps; this only decides what the screens show.
// After the popup, the status line and HOT badge keep showing the fault.
void onHotplateEvent(HotplateEvent event, const char *text)
{
  switch (event)
  {
  case HotplateEvent::Fault:
    PopupManager::showError(text, "Heater fault");
    break;
  case HotplateEvent::Done:
    setStatus("Done", 10000);
    break;
  case HotplateEvent::Message:
    setStatus(text, 5000);
    break;
  case HotplateEvent::AutotuneDone:
    setStatus("Autotune done", 10000);
    break;
  case HotplateEvent::AutotuneFailed:
    setStatus("Autotune failed", 10000);
    break;
  case HotplateEvent::AutotuneAborted:
    setStatus("Autotune aborted", 3000);
    break;
  default:
    break;
  }
}

// -------------------- Serial --------------------
// Handle WiFi setup commands
void handleWiFiCommand(const String &command)
{
  int colon = command.indexOf(':');
  int comma = command.indexOf(',');
  if (colon < 0 || comma < colon)
  {
    Serial.println("Invalid format. Use 'wifi1:ssid,password' or 'wifi2:ssid,password'");
    return;
  }
  String which = command.substring(0, colon);
  String ssid = command.substring(colon + 1, comma);
  String password = command.substring(comma + 1);

  if (which == "wifi1")
  {
    ssid1 = ssid;
    password1 = password;
    Serial.println("Saved Wi-Fi network 1: " + ssid1 + " (password saved)");
    if (prefsOk)
    {
      prefs.putString("ssid1", ssid1);
      prefs.putString("password1", password1);
    }
  }
  else if (which == "wifi2")
  {
    ssid2 = ssid;
    password2 = password;
    Serial.println("Saved Wi-Fi network 2: " + ssid2 + " (password saved)");
    if (prefsOk)
    {
      prefs.putString("ssid2", ssid2);
      prefs.putString("password2", password2);
    }
  }
  else
  {
    Serial.println("Invalid format. Use 'wifi1:ssid,password' or 'wifi2:ssid,password'");
    return;
  }
  wifiRetryNow = true; // connectToWiFi() tries right away
}

void printHelp()
{
  hotplate.printHelp();
  Serial.println("Board commands:");
  Serial.println("  wifi1:ssid,password   wifi2:ssid,password");
}

// Collects characters without blocking; a command runs when its newline arrives.
// Commands need a newline at the end (Serial Monitor: "Newline" or "Both NL & CR").
void checkSerial()
{
  static String line;
  while (Serial.available() > 0)
  {
    char c = Serial.read();
    if (c == '\n' || c == '\r')
    {
      line.trim();
      // The library's commands first (pid, ff, autotune, upload, stop, help), then this board's
      if (line.length() > 0 && !hotplate.handleCommand(line))
      {
        if (line.startsWith("wifi"))
          handleWiFiCommand(line);
        else
          printHelp();
      }
      line = "";
    }
    else if (line.length() < 300)
    {
      line += c;
    }
  }
}

// -------------------- Wi-Fi and updates --------------------
// Called from loop(), so nothing here may block: the heater is only controlled in
// hotplate.update(), and the loop watchdog resets the chip after 5 s.

// Non-blocking: while the "Wifi" setting is on, tries the saved networks (alternating) every minute
void connectToWiFi()
{
  if (!settingsScreen->getSettingValue("Wifi"))
  {
    if (WiFi.getMode() != WIFI_OFF)
    {
      WiFi.mode(WIFI_OFF);
      wifiWasConnected = false;
      Serial.println("Wi-Fi off (setting)");
    }
    return;
  }

  if (WiFi.status() == WL_CONNECTED)
  {
    if (!wifiWasConnected)
    {
      wifiWasConnected = true;
      Serial.println("Wi-Fi connected to " + WiFi.SSID() + ", IP " + WiFi.localIP().toString() +
                     ", gateway " + WiFi.gatewayIP().toString() + ", hostname " + String(WiFi.STA.getHostname()) +
                     ", MAC " + WiFi.macAddress());
      if (!otaStarted)
        setupOta();
    }

    static bool updateChecked = false;
    // The HTTP request blocks for a few seconds, so never while heating
    if (!updateChecked && !hotplate.isRunning())
    {
      updateChecked = true;
      if (settingsScreen->getSettingValue("Auto Update"))
        checkForUpdate();
    }
    return;
  }

  if (wifiWasConnected)
  {
    wifiWasConnected = false;
    Serial.println("Wi-Fi disconnected, will retry");
  }

  if (!wifiRetryNow && millis() - lastWifiAttemptMs < WIFI_RETRY_MS)
    return;
  wifiRetryNow = false;
  lastWifiAttemptMs = millis();

  static bool useFirst = true;
  const String &ssid = useFirst ? ssid1 : ssid2;
  const String &password = useFirst ? password1 : password2;
  useFirst = !useFirst;
  if (ssid.length() == 0)
    return;

  Serial.println("Connecting to " + ssid + "...");
  // The name the router and the Arduino IDE see. WiFi.setHostname() is only applied when
  // Wi-Fi turns on, so it's also set on the interface itself in case it was already on.
  WiFi.setHostname(OTA_HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.STA.setHostname(OTA_HOSTNAME);
  WiFi.begin(ssid.c_str(), password.c_str());
}

// Full-screen progress while an OTA upload runs (the menu isn't drawn during it)
void drawOtaScreen(int percent)
{
  canvas.fillSprite(TFT_BLACK);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextSize(1);
  canvas.setFreeFont(&Nunito_Menu_L_Bold);
  canvas.setTextColor(0xfa60);
  canvas.drawString("Updating firmware", 10, 24);
  canvas.setFreeFont(&Nunito_Body_M);
  canvas.setTextColor(TFT_WHITE);
  canvas.drawString("Heater off. Don't unplug.", 10, 56);
  canvas.drawString(String(percent) + "%", 10, 88);
  drawProgressBar(percent / 100.0f);
  canvas.pushSprite(0, 0);
}

// Upload from the Arduino IDE over Wi-Fi. Started once, the first time Wi-Fi connects.
void setupOta()
{
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  if (strlen(OTA_PASSWORD) > 0)
    ArduinoOTA.setPassword(OTA_PASSWORD);

  ArduinoOTA.onStart([]()
                     {
    hotplate.stop();  // Heater off for the whole upload
    disableLoopWDT(); // handle() blocks until the upload is done
    Serial.println("OTA update starting, heater off");
    drawOtaScreen(0); });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total)
                        {
    static int lastPercent = -1;
    int percent = total > 0 ? (int)((uint64_t)done * 100 / total) : 0;
    if (percent != lastPercent)
    {
      lastPercent = percent;
      drawOtaScreen(percent);
    } });
  ArduinoOTA.onEnd([]()
                   {
    Serial.println("OTA update done, restarting");
    drawOtaScreen(100); });
  ArduinoOTA.onError([](ota_error_t error)
                     {
    Serial.printf("OTA update failed (error %u), still running the old firmware\n", error);
    enableLoopWDT();
    PopupManager::showError("Firmware update failed", "Update"); });

  ArduinoOTA.begin();
  otaStarted = true;
  Serial.println("OTA ready: upload from the Arduino IDE to network port '" + String(OTA_HOSTNAME) + "'");
}

// Blocks for up to a few seconds. Only called while the heater is idle, with the
// loop watchdog paused so a slow server can't reset the chip.
void checkForUpdate()
{
  if (WiFi.status() != WL_CONNECTED || hotplate.isRunning())
    return;

  disableLoopWDT();
  http.setConnectTimeout(4000);
  http.setTimeout(4000);
  http.begin("https://theyoungmaker.ddns.net/pages/Hotplate/api/hotplate_version.html");

  int httpResponseCode = http.GET();
  if (httpResponseCode > 0)
  {
    Serial.print("HTTP Response code: ");
    Serial.println(httpResponseCode);

    String payload = http.getString();
    Serial.println(payload);

    StaticJsonDocument<48> doc;
    DeserializationError error = deserializeJson(doc, payload);
    if (error)
    {
      Serial.print("deserializeJson() failed: ");
      Serial.println(error.c_str());
    }
    else
    {
      availableVersion = doc["version"].as<float>();
      Serial.print("Current Version: ");
      Serial.println(currentVersion);
      Serial.print("Available Version: ");
      Serial.println(availableVersion);
    }
  }
  else
  {
    Serial.print("HTTP Request failed: ");
    Serial.println(httpResponseCode);
  }

  http.end();
  enableLoopWDT();

  if (availableVersion > currentVersion)
    updateAvailable = true;
  if (updateAvailable)
  {
    // TODO: call update() once the online update code in it is finished
    PopupManager::showInfo("A firmware update is available", "Update");
  }
}

void update()
{
  // Online update from the server: not implemented yet. Call hotplate.stop() before
  // flashing, and keep the watchdog fed (feedLoopWDT) or paused during the download.
}

// -------------------- Drawing helpers --------------------
// Draws a 160x80-era icon at UI_SCALE. Black pixels are the icon background.
void drawIcon(int x, int y, int width, int height, const uint16_t *image)
{
  for (int row = 0; row < height; row++)
  {
    for (int col = 0; col < width; col++)
    {
      uint16_t color = image[row * width + col];
      if (color != TFT_BLACK)
      {
        canvas.fillRect(x + col * UI_SCALE, y + row * UI_SCALE, UI_SCALE, UI_SCALE, color);
      }
    }
  }
}

void ensureTempFont()
{
  if (!tempFontLoaded)
  {
    tempTextSprite.loadFont(Nunito_Bold_Temp);
    tempFontLoaded = true;
  }
}

int tempTextWidth(const String &text)
{
  ensureTempFont();
  return tempTextSprite.textWidth(text) * UI_SCALE;
}

// Smooth fonts ignore setTextSize, so the text is rendered once and copied at UI_SCALE.
// The font stays loaded and the sprite is only reallocated when it needs to grow.
void drawTempText(const String &text, int x, int y)
{
  ensureTempFont();
  int width = tempTextSprite.textWidth(text);
  int height = tempTextSprite.fontHeight();

  if (width > tempSpriteWidth || height != tempSpriteHeight)
  {
    tempTextSprite.deleteSprite();
    if (tempTextSprite.createSprite(width, height) == nullptr)
    {
      tempSpriteWidth = 0;
      tempSpriteHeight = 0;
      return;
    }
    tempSpriteWidth = width;
    tempSpriteHeight = height;
  }

  tempTextSprite.fillSprite(TFT_BLACK);
  tempTextSprite.setTextColor(TFT_WHITE, TFT_BLACK);
  tempTextSprite.drawString(text, 0, 0);
  for (int row = 0; row < height; row++)
  {
    for (int col = 0; col < width; col++)
    {
      uint16_t color = tempTextSprite.readPixel(col, row);
      if (color != TFT_BLACK)
      {
        canvas.fillRect(x + col * UI_SCALE, y + row * UI_SCALE, UI_SCALE, UI_SCALE, color);
      }
    }
  }
}

void drawProgressBar(float fraction)
{
  const int x = uiX(5);
  const int y = uiY(60);
  const int width = uiX(150);
  const int height = uiX(10);
  int filled = int(constrain(fraction, 0.0f, 1.0f) * width);

  canvas.fillSmoothRoundRect(x, y, width, height, height / 2, 0x320A, TFT_BLACK);
  if (filled >= height) // Narrower than the rounded ends can be drawn
  {
    canvas.fillSmoothRoundRect(x, y, filled, height, height / 2, 0xFC87, TFT_BLACK);
  }
}

// Status line between the temperatures and the progress bar.
// A fault wins over a status message, which wins over the screen's own text.
void drawStatusLine(const String &normalText, uint16_t normalColor)
{
  canvas.setFreeFont();
  canvas.setTextSize(UI_SCALE);
  if (hotplate.fault() != HeaterFault::None)
  {
    canvas.setTextColor(TFT_RED);
    canvas.drawString(hotplate.faultText(), uiX(6), uiY(48));
  }
  else if (statusMessage.length() > 0 && (long)(statusUntilMs - millis()) > 0)
  {
    canvas.setTextColor(TFT_YELLOW);
    canvas.drawString(statusMessage, uiX(6), uiY(48));
  }
  else
  {
    canvas.setTextColor(normalColor);
    canvas.drawString(normalText, uiX(6), uiY(48));
  }
}

// Autotune shows on every screen. Otherwise shown on every screen except
// Reflow/Heat, which display the temperature themselves.
void drawHotBadge()
{
  String text;
  String tempText = String(lroundf(hotplate.temp())) + "C";
  if (hotplate.mode() == RunMode::Autotune)
  {
    if (currentScreen == &calibrationScreen)
      return; // The wizard shows its own progress
    text = "TUNE " + tempText;
  }
  else
  {
    if (currentScreen == &reflowScreen || currentScreen == &heatScreen)
      return;
    bool hot = hotplate.tempValid() && hotplate.temp() >= HOT_WARNING_TEMP;
    if (hotplate.fault() != HeaterFault::None)
      text = hotplate.faultText();
    else if (hot)
      text = "HOT " + tempText;
    else
      return;
  }

  // Same 20 px Nunito as the rest of the large UI, left of the menu scrollbar
  canvas.setFreeFont(&Nunito_Body_M);
  canvas.setTextSize(1);
  canvas.setTextDatum(TL_DATUM);
  int w = canvas.textWidth(text) + 14;
  int h = 26;
  int x = menu.getTftWidth() - w - 14;
  int y = 4;
  canvas.fillSmoothRoundRect(x, y, w, h, 8, TFT_RED, TFT_BLACK);
  canvas.setTextColor(TFT_WHITE);
  canvas.drawString(text, x + 7, y + 4);
}

void drawReflowProfile(int mode)
{
  const ReflowProfile &profile = hotplate.profile(mode);

  // Constants for graph layout
  const int screenWidth = menu.getTftWidth();
  const int screenHeight = menu.getTftHeight();
  const int marginLeft = 12;
  const int marginTop = 20;
  const int marginBottom = 20;
  const int graphWidth = screenWidth - 2 * marginLeft;
  const int graphHeight = screenHeight - marginTop - marginBottom;
  const int axisY = marginTop + graphHeight;

  // Find the max time and temperature values
  int maxTime = 0;
  int maxTemp = 0;
  for (int i = 0; i < HOTPLATE_PROFILE_STEPS; i++)
  {
    maxTime = max(maxTime, profile.steps[i][0]);
    maxTemp = max(maxTemp, profile.steps[i][1]);
  }

  float timeScale = static_cast<float>(graphWidth) / maxTime;
  float tempScale = static_cast<float>(graphHeight) / maxTemp;

  // Draw axes
  canvas.drawLine(0, axisY, screenWidth, axisY, TFT_WHITE);

  // Draw temperature profile
  for (int i = 0; i < HOTPLATE_PROFILE_STEPS - 1; i++)
  {
    int x1 = marginLeft + static_cast<int>(profile.steps[i][0] * timeScale);
    int y1 = marginTop + graphHeight - static_cast<int>(profile.steps[i][1] * tempScale);
    int x2 = marginLeft + static_cast<int>(profile.steps[i + 1][0] * timeScale);
    int y2 = marginTop + graphHeight - static_cast<int>(profile.steps[i + 1][1] * tempScale);
    canvas.drawLine(x1, y1, x2, y2, TFT_GREEN);
  }

  // Display temperature values and time labels
  for (int i = 0; i < HOTPLATE_PROFILE_STEPS; i++)
  {
    int x = marginLeft + static_cast<int>(profile.steps[i][0] * timeScale);
    int y = marginTop + graphHeight - static_cast<int>(profile.steps[i][1] * tempScale);

    canvas.drawCircle(x, y, 2, TFT_RED);
    canvas.setCursor(x - 10, y - 8);
    canvas.setFreeFont(&TomThumb);
    canvas.setTextSize(UI_SCALE);
    canvas.setTextColor(TFT_RED);
    canvas.print(profile.steps[i][1]);

    // Display time labels at intervals of 30 seconds
    if (i == 0 || (profile.steps[i][0] - profile.steps[i - 1][0]) >= 30)
    {
      canvas.drawLine(x, axisY, x, axisY + 4, TFT_WHITE);
      String timeLabel = String(profile.steps[i][0]);
      int labelWidth = canvas.textWidth(timeLabel);
      canvas.setCursor(constrain(x - labelWidth / 2, 0, screenWidth - labelWidth), screenHeight - 3);
      canvas.setTextColor(TFT_WHITE);
      canvas.print(timeLabel);
    }
  }
}

void getHeatingTimeString(String &timeString)
{
  if (hotplate.mode() == RunMode::Heat || hotplate.mode() == RunMode::Reflow)
    timeString = HotplateCore::formatClock(hotplate.runElapsedSec());
  else
    timeString = "0:00";
}

// -------------------- Buttons --------------------
// True on the release of a short Select press. A long press is the library's "back".
// After a screen change it waits for the button to be released once, so the press
// that opened the screen can't also start a run.
bool selectShortPress()
{
  static Screen *armedScreen = nullptr;
  static bool armed = false;
  static bool down = false;
  static unsigned long pressStart = 0;

  if (currentScreen != armedScreen)
  {
    armedScreen = currentScreen;
    armed = false;
    down = false;
  }

  bool pressed = digitalRead(menu.SelectButton()) == HIGH;
  if (!armed)
  {
    if (!pressed)
      armed = true;
    return false;
  }
  if (pressed && !down)
  {
    down = true;
    pressStart = millis();
  }
  else if (!pressed && down)
  {
    down = false;
    return millis() - pressStart < 250;
  }
  return false;
}

// Single press steps `value` by delta; holding repeats it every 100 ms
void handleStepButton(int pin, HeatButton &button, int &value, int delta, int minValue, int maxValue)
{
  bool isPressed = (digitalRead(pin) == HIGH);
  unsigned long now = millis();

  if (isPressed && !button.wasPressed)
  {
    button.pressStart = now;
    button.lastRepeat = now;
    button.wasPressed = true;
  }
  else if (isPressed && (now - button.pressStart >= 600))
  {
    button.longPressActive = true;
    if (now - button.lastRepeat >= 100)
    {
      button.lastRepeat = now;
      value = constrain(value + delta, minValue, maxValue);
    }
  }
  else if (!isPressed && button.wasPressed)
  {
    if (!button.longPressActive)
      value = constrain(value + delta, minValue, maxValue);
    button.wasPressed = false;
    button.longPressActive = false;
  }
}

bool anyButtonPressed()
{
  return digitalRead(menu.UpButton()) == HIGH || digitalRead(menu.DownButton()) == HIGH ||
         digitalRead(menu.SelectButton()) == HIGH;
}

void addProfileMenuItems()
{
  static bool itemsAdded = false; // Items are added only once

  if (!itemsAdded)
  {
    for (int i = 0; i < hotplate.profileCount(); i++)
      profilesMenu.addItem(hotplate.profile(i).name, &profilesScreen);
    itemsAdded = true;
  }

  menu.redirectToScreen(&profilesMenu);
}

// -------------------- Calibration screen (autotune wizard) --------------------
// Laid out directly in 320x172 pixels: titles in the 24 px bold menu font, text in 20 px.
// Each page fits 4 lines of text between the title and the button hint at the bottom.
// Pages: Intro -> Before starting -> Test temperature -> Running -> Result.
const int CAL_X = 10;
const int CAL_BODY_Y = 38; // First text line, below the title
const int CAL_LINE_H = 24;
const uint16_t CAL_TITLE_COLOR = 0xfa60;
const uint16_t CAL_HINT_COLOR = 0x8410;
const uint16_t CAL_GOOD_COLOR = 0x4EF0;
const uint16_t CAL_INFO_COLOR = 0x653F;

void calTitle(const String &text, uint16_t color)
{
  canvas.setFreeFont(&Nunito_Menu_L_Bold);
  canvas.setTextSize(1);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(color);
  canvas.drawString(text, CAL_X, 4);
}

// Draws word-wrapped text from y; returns the y below the last line
int calText(const String &text, int y, uint16_t color)
{
  canvas.setFreeFont(&Nunito_Body_M);
  canvas.setTextSize(1);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(color);
  const int maxWidth = menu.getTftWidth() - 2 * CAL_X;

  String line;
  unsigned int i = 0;
  while (i <= text.length())
  {
    int space = text.indexOf(' ', i);
    if (space < 0)
      space = text.length();
    String word = text.substring(i, space);
    String trial = line;
    if (trial.length() > 0)
      trial += " ";
    trial += word;
    if (line.length() > 0 && canvas.textWidth(trial) > maxWidth)
    {
      canvas.drawString(line, CAL_X, y);
      y += CAL_LINE_H;
      line = word;
    }
    else
    {
      line = trial;
    }
    i = space + 1;
  }
  if (line.length() > 0)
  {
    canvas.drawString(line, CAL_X, y);
    y += CAL_LINE_H;
  }
  return y;
}

// Button help on the bottom line
void calHint(const String &text)
{
  calText(text, menu.getTftHeight() - CAL_LINE_H, CAL_HINT_COLOR);
}

void drawCalIntro()
{
  calTitle("PID Autotune", CAL_TITLE_COLOR);
  int y = calText("Learns how your plate heats so it can hold temperatures precisely. Results are saved.", CAL_BODY_Y, TFT_WHITE);
  calText("Takes about " + HotplateCore::formatMinutes(hotplate.autotuneEstimateSec(calSetpoint, hotplate.temp())) + ".", y + 6, CAL_INFO_COLOR);
  calHint("OK: next     Hold OK: exit");
}

void drawCalPrep()
{
  calTitle("Before starting", CAL_TITLE_COLOR);
  int y = CAL_BODY_Y;
  y = calText("- Nothing on the plate", y, TFT_WHITE);
  y = calText("- Thermocouple clamped on", y, TFT_WHITE);

  // Green: cool enough to also measure the heat-up rate. Yellow: can run. Red: too warm.
  float t = hotplate.temp();
  uint16_t tempColor = TFT_RED;
  if (t <= calSetpoint - 55)
    tempColor = CAL_GOOD_COLOR;
  else if (t <= calSetpoint - 10)
    tempColor = TFT_YELLOW;
  y = calText("- Plate cool: now " + String(lroundf(t)) + " C", y, tempColor);
  y = calText("- Gets to ~" + String(calSetpoint + 15) + " C: keep clear", y, TFT_WHITE);
  calHint("OK: next     Hold OK: exit");
}

void drawCalChoose()
{
  calTitle("Test temperature", CAL_TITLE_COLOR);

  // Setpoint, centered
  String value = "< " + String(calSetpoint) + " C >";
  canvas.setFreeFont(&Nunito_Menu_L_Bold);
  canvas.setTextSize(1);
  canvas.setTextDatum(TL_DATUM);
  canvas.setTextColor(TFT_WHITE);
  canvas.drawString(value, (menu.getTftWidth() - canvas.textWidth(value)) / 2, CAL_BODY_Y);

  float t = hotplate.temp();
  int y = CAL_BODY_Y + 34;
  y = calText("Estimated time: ~" + HotplateCore::formatMinutes(hotplate.autotuneEstimateSec(calSetpoint, t)), y, CAL_INFO_COLOR);

  HeaterFault fault = hotplate.fault();
  if (calError.length() > 0 && (long)(calErrorUntilMs - millis()) > 0)
    calText(calError, y, TFT_RED);
  else if (fault != HeaterFault::None && fault != HeaterFault::NoRise)
    calText("Fault: " + String(hotplate.faultText()), y, TFT_RED);
  else if (!hotplate.tempValid())
    calText("No temperature reading", y, TFT_RED);
  else if (t > calSetpoint - 10)
    calText("Plate too warm (" + String(lroundf(t)) + " C), wait below " + String(calSetpoint - 10) + " C", y, TFT_RED);
  else if (t > calSetpoint - 55)
    calText("Warm plate: heat-up speed won't be measured", y, TFT_YELLOW);
  else
    calText("Pick a value near where you reflow.", y, TFT_WHITE);

  calHint("Up/Down: change     OK: start");
}

void drawCalRunning(const AutotuneStatus &at)
{
  calTitle("Autotuning at " + String(at.setpoint) + " C", CAL_TITLE_COLOR);

  String stage;
  if (at.stage == AutotuneStage::HeatUp)
    stage = "Heating up at full power";
  else if (at.cycle < 0)
    stage = "Cooling from the overshoot";
  else
  {
    stage = "Cycle " + String(at.cycle + 1) + " of " + String(at.totalCycles);
    if (at.cycle < at.warmupCycles)
      stage += " (warm-up)";
  }

  int y = CAL_BODY_Y;
  y = calText(stage, y, TFT_WHITE);
  y = calText("Plate " + String(hotplate.temp(), 1) + " C    Heater " + (at.heaterOn ? "ON" : "off"), y,
              at.heaterOn ? 0xFC87 : TFT_WHITE);
  y = calText("Elapsed " + HotplateCore::formatClock(at.elapsedSec) + "    Left ~" + HotplateCore::formatMinutes(at.remainingSec),
              y, CAL_INFO_COLOR);

  unsigned long total = at.elapsedSec + at.remainingSec;
  drawProgressBar(total > 0 ? float(at.elapsedSec) / float(total) : 0.0f);
  calHint("Any button: abort");
}

void drawCalResult(const AutotuneStatus &at)
{
  int y = CAL_BODY_Y;
  if (at.result == AutotuneResult::Done)
  {
    calTitle("Autotune done", CAL_GOOD_COLOR);
    y = calText("New settings saved:", y, TFT_WHITE);
    y = calText("Kp " + String(hotplate.kp(), 1) + "   Ki " + String(hotplate.ki(), 3) + "   Kd " + String(hotplate.kd(), 0), y, CAL_INFO_COLOR);
    y = calText("Holds " + String(at.setpoint) + " C at " + String(at.holdDutyAtSetpoint * 100, 0) + "% power", y, CAL_INFO_COLOR);
    if (at.rateMeasured)
      y = calText("Heats " + String(at.heatRateCPerS * 60, 0) + " C/min at full power", y, CAL_INFO_COLOR);
    calHint("OK: done");
  }
  else
  {
    if (at.result == AutotuneResult::Aborted)
      calTitle("Autotune stopped", TFT_YELLOW);
    else
      calTitle("Autotune failed", TFT_RED);
    if (at.resultText.length() > 0)
      y = calText(at.resultText, y, TFT_WHITE);
    y = calText("Settings unchanged.", y, CAL_HINT_COLOR);
    calHint("OK: back");
  }
}

void calibrationDraw()
{
  AutotuneStatus at = hotplate.autotuneStatus();
  if (at.running)
    calPage = CalRunning;
  else if (calPage == CalRunning)
    calPage = CalResult; // Finished, failed or aborted

  // Always called so it keeps track of the button; the press that aborted
  // an autotune mustn't also skip past the result
  bool ok = selectShortPress() && !recentlyAborted();

  switch (calPage)
  {
  case CalIntro:
    if (ok)
      calPage = CalPrep;
    drawCalIntro();
    break;
  case CalPrep:
    if (ok)
      calPage = CalChoose;
    drawCalPrep();
    break;
  case CalChoose:
    handleStepButton(menu.UpButton(), calUpButton, calSetpoint, 10, HotplateCore::AUTOTUNE_MIN_SETPOINT, HotplateCore::AUTOTUNE_MAX_SETPOINT);
    handleStepButton(menu.DownButton(), calDownButton, calSetpoint, -10, HotplateCore::AUTOTUNE_MIN_SETPOINT, HotplateCore::AUTOTUNE_MAX_SETPOINT);
    if (ok)
    {
      String error;
      if (hotplate.startAutotune(calSetpoint, &error))
      {
        calPage = CalRunning;
        if (prefsOk)
          prefs.putInt("at_sp", calSetpoint);
      }
      else
      {
        calError = error;
        calErrorUntilMs = millis() + 4000;
        hotplate.beep(1, 100, 0);
      }
    }
    drawCalChoose();
    break;
  case CalRunning:
    drawCalRunning(at);
    break;
  case CalResult:
    if (ok)
      calPage = CalIntro;
    drawCalResult(at);
    break;
  }
}

// -------------------- Screens --------------------
void setupScreens()
{
  reflowScreen.customDraw = []()
  {
    bool reflowing = hotplate.mode() == RunMode::Reflow;

    if (!reflowing && (digitalRead(menu.UpButton()) == HIGH) && (up_button_clicked == 0))
    {
      // Change reflow profile
      selectedReflowProfile++;
      if (selectedReflowProfile >= hotplate.profileCount())
        selectedReflowProfile = 0;
      up_button_clicked = 1;
    }
    if (digitalRead(menu.UpButton()) == LOW)
      up_button_clicked = 0;

    if (selectShortPress() && !recentlyAborted())
    {
      if (reflowing)
      {
        hotplate.stop();
        setStatus("Stopped", 3000);
      }
      else
      {
        String error;
        if (hotplate.startReflow(selectedReflowProfile, &error))
        {
          if (prefsOk && selectedReflowProfile != last_profile)
          {
            prefs.putInt("last_profile", selectedReflowProfile);
            last_profile = selectedReflowProfile;
          }
        }
        else
        {
          setStatus(error, 3000);
        }
      }
      reflowing = hotplate.mode() == RunMode::Reflow;
    }

    String formattedTime;
    getHeatingTimeString(formattedTime);
    const int tft_width = menu.getTftWidth();
    canvas.setFreeFont();
    canvas.setTextSize(UI_SCALE);
    int16_t time_width = canvas.textWidth(formattedTime);
    int x_time = tft_width - time_width - uiX(2);
    drawIcon(x_time - uiX(15), uiY(7), 11, 12, Clock);
    canvas.setTextColor(0x4EF0);
    canvas.drawString(formattedTime, x_time, uiY(9));

    // Running: the profile's current target. Idle: the profile's peak.
    int shownTarget = reflowing ? hotplate.reflowTarget() : hotplate.profilePeakTemp(selectedReflowProfile);
    String heatTempStr = String(shownTarget) + " C";
    int16_t target_temp_width = canvas.textWidth(heatTempStr);
    int x_target_temp = tft_width - target_temp_width - uiX(2);
    drawIcon(x_target_temp - uiX(15), uiY(32), 12, 12, Target);
    canvas.setTextColor(0xFFFF);
    canvas.drawString(heatTempStr, x_target_temp, uiY(34));

    String currentTempStr = String(lroundf(hotplate.temp()));
    drawTempText(currentTempStr, UI_TEMP_X, uiY(30));
    drawIcon(UI_TEMP_X + tempTextWidth(currentTempStr) + uiX(2), uiY(30), 20, 15, c_icon);
    canvas.setTextColor(0x653F);
    canvas.setTextSize(UI_SCALE);
    canvas.drawString(hotplate.profile(selectedReflowProfile).name, uiX(22), uiY(9));
    drawIcon(uiX(6), uiY(7), 12, 12, Reflow);
    drawIcon(uiX(8), uiY(32), 9, 11, Fire);

    // Progress through the profile (stays full after a finished run of this profile)
    drawProgressBar(hotplate.reflowProfile() == selectedReflowProfile ? hotplate.reflowProgress() : 0.0f);

    if (reflowing)
      drawStatusLine(HotplateCore::phaseName(hotplate.phase()), TFT_WHITE);
    else
      drawStatusLine("OK: start", 0x8410);
  };
  heatScreen.customDraw = []()
  {
    handleStepButton(menu.UpButton(), heatUpButton, heatSetpoint, 5, 0, hotplate.maxSetpoint());
    handleStepButton(menu.DownButton(), heatDownButton, heatSetpoint, -5, 0, hotplate.maxSetpoint());
    hotplate.setHeatSetpoint(heatSetpoint); // Changes apply while heating

    bool heating = hotplate.mode() == RunMode::Heat;
    if (selectShortPress() && !recentlyAborted())
    {
      if (heating)
      {
        hotplate.stop();
        setStatus("Stopped", 3000);
      }
      else
      {
        String error;
        if (hotplate.startHeat(heatSetpoint, &error))
        {
          if (prefsOk)
            prefs.putInt("heat_setpoint", heatSetpoint);
        }
        else
        {
          setStatus(error, 3000);
        }
      }
      heating = hotplate.mode() == RunMode::Heat;
    }

    String formattedTime;
    getHeatingTimeString(formattedTime);
    const int tft_width = menu.getTftWidth();

    // Time icon and formatted time
    canvas.setFreeFont();
    canvas.setTextSize(UI_SCALE);
    int16_t time_width = canvas.textWidth(formattedTime);
    int16_t time_x_pos = tft_width - time_width - uiX(2);
    drawIcon(time_x_pos - uiX(15), uiY(7), 11, 12, Clock);
    canvas.setTextColor(0x4EF0);
    canvas.drawString(formattedTime, time_x_pos, uiY(9));

    // Target temperature
    String heatTempStr = String(heatSetpoint);
    int16_t x_target_temp = tft_width - tempTextWidth(heatTempStr) - uiX(22);
    drawIcon(tft_width - uiX(22), uiY(30), 20, 15, c_icon);
    drawIcon(x_target_temp - uiX(15), uiY(32), 12, 12, Target);
    drawTempText(heatTempStr, x_target_temp, uiY(30));

    // Current temperature
    float t = hotplate.temp();
    String currentTempStr = String(lroundf(t));
    drawTempText(currentTempStr, UI_TEMP_X, uiY(30));
    drawIcon(UI_TEMP_X + tempTextWidth(currentTempStr) + uiX(2), uiY(30), 20, 15, c_icon);

    // Title and fire icon
    canvas.setTextColor(0x653F);
    canvas.setTextSize(UI_SCALE);
    canvas.drawString("Manual Heat", uiX(2), uiY(9));
    drawIcon(uiX(8), uiY(32), 9, 11, Fire);

    drawProgressBar((heatSetpoint > 0) ? t / heatSetpoint : 0.0f);

    if (heating)
      drawStatusLine(fabs(t - heatSetpoint) <= 3 ? "Holding" : "Heating", TFT_WHITE);
    else
      drawStatusLine("OK: start", 0x8410);
  };
  profilesScreen.customDraw = []()
  {
    canvas.fillScreen(TFT_BLACK);
    drawReflowProfile(profilesMenu.getIndex());
  };
  calibrationScreen.customDraw = []()
  {
    calibrationDraw();
  };
}

void setup()
{
  // Heater off before anything else can run
  HotplateCore::forceHeaterOff(HEATER_PIN);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== BOOTING OpenHotplate (HotplateCore) ===");

  // Settings screen
  settingsScreen = new SettingsScreen("Settings");
  settingsScreen->addBooleanSetting("Auto Update", true);
  settingsScreen->addBooleanSetting("Wifi", true);

  // Main menu
  mainMenu.addItem("Reflow", &reflowScreen, nullptr, (const uint16_t *)Menu_icon_32_1, Menu_icon_32_1_alpha);
  mainMenu.addItem("Heat", &heatScreen, nullptr, (const uint16_t *)Menu_icon_32_2, Menu_icon_32_2_alpha);
  mainMenu.addItem("Profiles", nullptr, addProfileMenuItems, (const uint16_t *)Menu_icon_32_3, Menu_icon_32_3_alpha);
  mainMenu.addItem("Calibrate", &calibrationScreen, nullptr, (const uint16_t *)Menu_icon_32_5, Menu_icon_32_5_alpha);
  mainMenu.addItem("Settings", settingsScreen, nullptr, (const uint16_t *)Menu_icon_32_4, Menu_icon_32_4_alpha);

  setupScreens();

  // Menu appearance
  menu.setMenuStyle(1);
  menu.setSelectionBorderColor(0xfa60);
  menu.setSelectionFillColor(0xfa60);
  menu.setScrollbarStyle(1);
  menu.setScrollbar(true);
  menu.setMenuFont(&Nunito_Menu_L);         // 24 px: the 16 px fonts look tiny on this display
  menu.setMenuFontBold(&Nunito_Menu_L_Bold);
  menu.setMenuScale(2);                      // Selection corners, scrollbar and icon area sized for 320x172
  menu.setMenuIconSize(32);                  // The 32x32 icons in menu_icons_32.h, drawn as they are
  menu.setDisplayRotation(1); // Landscape, 320x172. Use 3 if the board mounts it upside down.
  menu.setButtonsMode("high"); // Buttons switch to 3V3. Must be set before begin(), which configures the pins.
  menu.begin(&mainMenu);

  // This sketch's settings. Keep booting without them.
  prefsOk = prefs.begin("OpenHotplate", false);
  if (!prefsOk)
    Serial.println("ERROR: Failed to open preferences! Board settings won't be saved.");
  if (prefsOk)
    prefs.remove("buzz_hz"); // Left over from the removed buzzer test, if it was saved

  // Heater control
  HotplateConfig cfg;
  cfg.heaterPin = HEATER_PIN;
  cfg.heaterDrive = HeaterDrive::SsrWindow;
  cfg.thermoClk = THERMO_CLK;
  cfg.thermoCs = THERMO_CS;
  cfg.thermoDo = THERMO_DO;
  cfg.buzzerPin = BUZZER_PIN;
  cfg.buzzerToneHz = BUZZER_TONE_HZ;
  cfg.maxTemp = 300;
  cfg.maxSetpoint = 280;
  cfg.latchFaults = false;
  hotplate.begin(cfg);
  hotplate.onEvent(onHotplateEvent);

  // Board settings
  if (prefsOk)
  {
    selectedReflowProfile = constrain(prefs.getInt("last_profile", 0), 0, hotplate.profileCount() - 1);
    heatSetpoint = constrain(prefs.getInt("heat_setpoint", heatSetpoint), 0, hotplate.maxSetpoint());
    calSetpoint = constrain(prefs.getInt("at_sp", calSetpoint), HotplateCore::AUTOTUNE_MIN_SETPOINT, HotplateCore::AUTOTUNE_MAX_SETPOINT);
    ssid1 = prefs.getString("ssid1", "");
    password1 = prefs.getString("password1", "");
    ssid2 = prefs.getString("ssid2", "");
    password2 = prefs.getString("password2", "");
  }
  last_profile = selectedReflowProfile;
  hotplate.setHeatSetpoint(heatSetpoint);

  Serial.println("=== SETUP COMPLETE ===");
  printHelp();

  // Resets the chip if loop() ever stalls for more than 5 s
  hotplate.enableWatchdog();
}

void loop()
{
  hotplate.update(); // Temperature, safety, heater control, buzzer: first, every loop

  // Leaving the screen that owns a run stops it
  if (hotplate.mode() == RunMode::Reflow && currentScreen != &reflowScreen)
  {
    hotplate.stop();
    Serial.println("Reflow stopped: left the Reflow screen");
  }
  if (hotplate.mode() == RunMode::Heat && currentScreen != &heatScreen)
  {
    hotplate.stop();
    Serial.println("Heat stopped: left the Heat screen");
  }

  // The calibration wizard starts over each time the screen is opened or left
  static Screen *lastScreen = nullptr;
  if (currentScreen != lastScreen)
  {
    if (currentScreen == &calibrationScreen || lastScreen == &calibrationScreen)
      calPage = (hotplate.mode() == RunMode::Autotune) ? CalRunning : CalIntro;
    lastScreen = currentScreen;
  }

  // A button press acknowledges: stops the "remove the board" beeps and silences the
  // fault alarm (except a stuck-on heater). The press still does its normal job too.
  if ((hotplate.alarmActive() || hotplate.buzzerBusy()) && anyButtonPressed())
    hotplate.silence();

  // Any button aborts an autotune
  if (hotplate.mode() == RunMode::Autotune && anyButtonPressed())
  {
    hotplate.abortAutotune("Stopped by a button press");
    autotuneAbortMs = millis();
  }

  // Same as menu.loop(), with the HOT badge drawn before the frame is pushed
  if (currentScreen != nullptr && !PopupManager::isActive())
    currentScreen->handleInput(); // Also draws the screen
  drawHotBadge();
  menu.drawCanvasOnTFT();

  checkSerial();
  connectToWiFi(); // Non-blocking; also checks for updates once connected

  // Arduino IDE uploads over Wi-Fi, only while the heater is idle (the IDE times out otherwise)
  if (otaStarted && !hotplate.isRunning())
    ArduinoOTA.handle();
}
