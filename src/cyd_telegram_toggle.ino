/*
 * CYD Telegram Toggle Bot  — v2 with Clock + Elapsed Timer
 * Hardware: ESP32-2432S028R ("Cheap Yellow Display")
 *
 * Screen layout (320x240 landscape):
 * ┌─────────────────────────────────────────┐  y=0
 * │  [HH:MM:SS]           [DD Mon YYYY]     │  top bar  0-38
 * ├─────────────────────────────────────────┤  y=38
 * │  ┌────────────────────────────────────┐ │
 * │  │           ON  /  OFF               │ │  state badge 44-104
 * │  └────────────────────────────────────┘ │
 * │  Since last toggle: 02m 14s             │  elapsed 112-124
 * └─────────────────────────────────────────┘  y=240
 *
 * Toggle: physical button on IO22 (pull to GND)
 *
 * Features:
 *   - NTP time sync (configure UTC offset below)
 *   - Live clock + date, updated every second via partial redraw (no flicker)
 *   - Elapsed time since last toggle, counting up every second
 *   - Boot: fetches last Telegram bot message to restore state
 *   - Touch toggle button -> sends Telegram only when state changes
 *   - RGB LED mirrors state (green = ON)
 *   - Web config UI at http://<device-ip>/ to set bot token & chat ID
 *
 * Libraries (Arduino Library Manager):
 *   - TFT_eSPI            by Bodmer          ** needs User_Setup.h (see bottom) **
 *   - XPT2046_Touchscreen by Paul Stoffregen
 *   - UniversalTelegramBot by Brian Lough    >= 1.3.0
 *   - ArduinoJson         by Benoit Blanchon >= 6.x
 */

#include <SPI.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <time.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <UniversalTelegramBot.h>
#include <ArduinoJson.h>

#ifndef KUNZ_FW
#define KUNZ_FW "unknown"           // set by kunz_version.py (git describe)
#endif

// ─────────────────────────────────────────────
// USER CONFIGURATION (compile-time defaults)
// These are used only if no value has been saved via the web interface.
// ─────────────────────────────────────────────
const char* WIFI_SSID     = "kunz_gsm2.4";
const char* WIFI_PASSWORD = "kunzkunz";

// Default Telegram credentials (overridden by NVS / web config)
#define DEFAULT_BOT_TOKEN  ""
#define DEFAULT_CHAT_ID    ""
#define DEFAULT_MSG_ON     "Place is now open!"
#define DEFAULT_MSG_OFF    "Place is closed :("

// Default Cloudflare Queue settings (overridden by NVS / web config)
// Queue HTTP endpoint: https://api.cloudflare.com/client/v4/accounts/{id}/queues/{id}/messages
#define DEFAULT_CF_QUEUE_URL  ""
#define DEFAULT_CF_API_TOKEN  ""
#define DEFAULT_CF_QUEUE_SEC  60   // periodic status publish interval in seconds
#define DEFAULT_CF_SVC_NAME   "presence-sensor"   // kunz.im (vikt-v/kunz-site) dispatches on this name

// NTP timezone — seconds east of UTC
//   UTC+0  London winter:  0
//   UTC+1  Berlin winter:  3600
//   UTC+2  Helsinki/Kyiv:  7200
//   UTC+3  Moscow:         10800
//   UTC-5  New York EST:  -18000
const long  NTP_UTC_OFFSET = 2 * 3600; // <-- set your offset here
const int   NTP_DST_OFFSET = 0;        // add 3600 during summer/DST if not auto
const char* NTP_SERVER     = "pool.ntp.org";

// MSG_ON / MSG_OFF are now runtime-configurable; these compile-time strings are kept
// only as fallback defaults when NVS is empty — use cfgMsgOn / cfgMsgOff everywhere.
// ─────────────────────────────────────────────

// ── CYD Pin Definitions ───────────────────────
#define XPT2046_IRQ   36
#define XPT2046_MOSI  32
#define XPT2046_MISO  39
#define XPT2046_CLK   25
#define XPT2046_CS    33

#define LED_RED    4
#define LED_GREEN 16
#define LED_BLUE  17

// PIN_BUTTON, BL_DIM_AFTER_MS, BL_FULL, and BL_DIM are runtime-configurable via the web UI.
// These compile-time values are the defaults written to NVS on first boot.
#define DEFAULT_BTN_PIN      22
#define DEFAULT_BL_DIM_AFTER_MS (60 * 1000UL)
#define DEFAULT_BL_FULL      255
#define DEFAULT_BL_DIM        10

#define TFT_BL_PIN      21
#define BL_PWM_CHANNEL   0
#define BL_PWM_FREQ   5000
#define BL_PWM_RES       8   // 8-bit: 0–255

#define SCREEN_W 320
#define SCREEN_H 240

// Touch calibration — run TouchCalibrate example if touches feel offset
#define TOUCH_MIN_X  200
#define TOUCH_MAX_X  3700
#define TOUCH_MIN_Y  240
#define TOUCH_MAX_Y  3800

// ── Layout ────────────────────────────────────
#define Y_TOPBAR_H    38
#define Y_BADGE_TOP   44
#define Y_BADGE_H     60
#define Y_ELAPSED_TOP 112

// ── Colours ───────────────────────────────────
#define COL_BG        TFT_BLACK
#define COL_TOPBAR    0x0014    // very dark navy
#define COL_ON_BADGE  0x0460    // dark green-teal
#define COL_OFF_BADGE 0x2104    // dark charcoal
#define COL_ELAPSED   0x8C71    // medium grey

// ── Runtime config (loaded from NVS, overrides compile-time defaults) ─
char     cfgWifiSsid[64];
char     cfgWifiPass[64];
char     cfgBotToken[128];
char     cfgChatIds[256]; // comma-separated list of chat IDs
char     cfgMsgOn[128];
char     cfgMsgOff[128];
uint8_t  cfgBtnPin    = DEFAULT_BTN_PIN;
uint32_t cfgBlDimMs   = DEFAULT_BL_DIM_AFTER_MS;
uint8_t  cfgBlFull    = DEFAULT_BL_FULL;
uint8_t  cfgBlDim     = DEFAULT_BL_DIM;
char     cfgApPass[16]; // random AP password, generated once and stored in NVS
char     cfgCfQueueUrl[192]; // Cloudflare Queue HTTP endpoint URL (empty = disabled)
char     cfgCfApiToken[72];  // Cloudflare API token with Queue write permission
uint32_t cfgCfQueueSec = DEFAULT_CF_QUEUE_SEC; // periodic publish interval (seconds)
char     cfgCfSvcName[64];   // service/device label included in every queue message

// ── Objects ───────────────────────────────────
TFT_eSPI tft;
SPIClass touchSPI(VSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);
WiFiClientSecure secureClient;
UniversalTelegramBot* bot = nullptr;
Preferences prefs;
WebServer webServer(80);

// ── State ─────────────────────────────────────
String        deviceIP       = "";
bool          toggleState    = false;
volatile bool          otaInProgress  = false;
String        lastSentText   = "";
unsigned long toggledAt      = 0;    // millis() at last toggle; 0 = unknown
bool          ntpSynced      = false;
unsigned long lastActivityAt = 0;    // millis() of last button press (for dimming)

// Cache for partial redraws
static char prevTime[12]    = "";
static char prevDate[16]    = "";
static char prevElapsed[32] = "";

// ── Kunz extras: printer status, "open until", closing message, still-open reminder ──
#define MAX_PRINTERS 3
#define KX_DEFAULT_PRINTERS  "Trident=trident.kunz.im\nVoron 2.4=voron24.kunz.im\nVoron 0=voron0.kunz.im"
#define KX_DEFAULT_CLOSEMSG "Before you leave: printers and lights off, windows closed, door locked. Thanks!"
#define KX_DEFAULT_REMIND_HR 1          // 01:00; -1 = off
#define Y_PRN_TOP     126               // printer panel: 3 rows of 26 px
#define PRN_ROW_H      26
#define COL_WARN      0xFB20            // orange

struct PrinterInfo {
  char  name[16];
  char  host[48];
  char  state[12];     // printing / paused / complete / standby / error / cancelled / offline / klipper
  float progress;      // 0..1
  long  leftMin;       // estimated minutes left, -1 unknown
  float nozzle, bed;   // °C
  float nozzleT, bedT; // targets
  bool  polled;
};
PrinterInfo printers[MAX_PRINTERS];
int  printerCount  = 0;
char cfgPrinters[200];
char cfgCloseMsg[200];
int  cfgRemindHour = KX_DEFAULT_REMIND_HR;

// "open until …": a time, a part of the day, or "late"; expires at untilEpoch
enum UntilKind { UK_NONE, UK_TIME, UK_MORNING, UK_AFTERNOON, UK_EVENING, UK_LATE };
UntilKind untilKind  = UK_NONE;
int       untilMin   = 0;     // HH*60+MM shown for UK_TIME
time_t    untilEpoch = 0;     // when the choice runs out (0 = until the switch goes CLOSED)
int       pickMin[3];         // picker: times 2 h apart from now
time_t    pickEpoch[3];
int       pickCount  = 0;
UntilKind pickPeriod = UK_LATE;
int       customMin  = 0;     // custom time, minutes from today's midnight (may pass 1440)
bool          awayActive  = false;   // "back in …": someone stepped out, space still OPEN
unsigned long awayUntilMs = 0;       // millis() when they are due back
char          awayAt[8]   = "";      // "19:05" (empty without a clock)
int           awayMins    = 0;
int  remindedYday  = -1;   // day of year the reminder was sent (once per night)

enum UiMode { UI_MAIN, UI_PICKER, UI_CUSTOM, UI_CLOSING, UI_REMINDER };
UiMode uiMode = UI_MAIN;
unsigned long uiModeAt = 0;
bool dimmed = false;

void loadExtras();
void saveExtras(const String& printersTxt, const String& closeMsgTxt, int remindHr);
void drawPrinterPanel();
void drawPrinterRow(int i);
void drawUntilLabel();
void exitToMain();
String currentNote();
void kunzExtrasTick();
void onToggled(bool nowOpen);

// ─────────────────────────────────────────────
// Telegram config — NVS persistence
// ─────────────────────────────────────────────

void loadConfig() {
  prefs.begin("tgcfg", /*readOnly=*/true);
  String wifiSsid = prefs.getString("wifiSsid",  WIFI_SSID);
  String wifiPass = prefs.getString("wifiPass",  WIFI_PASSWORD);
  String token    = prefs.getString("botToken",  DEFAULT_BOT_TOKEN);
  String chatIds  = prefs.getString("chatId",    DEFAULT_CHAT_ID);
  String msgOn    = prefs.getString("msgOn",     DEFAULT_MSG_ON);
  String msgOff = prefs.getString("msgOff",    DEFAULT_MSG_OFF);
  cfgBtnPin   = (uint8_t)  prefs.getUInt("btnPin",   DEFAULT_BTN_PIN);
  cfgBlDimMs  = (uint32_t) prefs.getUInt("blDimMs",  DEFAULT_BL_DIM_AFTER_MS);
  cfgBlFull   = (uint8_t)  prefs.getUInt("blFull",   DEFAULT_BL_FULL);
  cfgBlDim    = (uint8_t)  prefs.getUInt("blDim",    DEFAULT_BL_DIM);
  String apPass = prefs.getString("apPass", "");
  String cfQueueUrl = prefs.getString("cfQueueUrl", DEFAULT_CF_QUEUE_URL);
  String cfApiToken = prefs.getString("cfApiToken", DEFAULT_CF_API_TOKEN);
  cfgCfQueueSec     = prefs.getUInt("cfQueueSec",  DEFAULT_CF_QUEUE_SEC);
  String cfSvcName  = prefs.getString("cfSvcName",  DEFAULT_CF_SVC_NAME);
  prefs.end();
  wifiSsid.toCharArray(cfgWifiSsid, sizeof(cfgWifiSsid));
  wifiPass.toCharArray(cfgWifiPass, sizeof(cfgWifiPass));
  token.toCharArray(cfgBotToken,   sizeof(cfgBotToken));
  chatIds.toCharArray(cfgChatIds,  sizeof(cfgChatIds));
  msgOn.toCharArray(cfgMsgOn,      sizeof(cfgMsgOn));
  msgOff.toCharArray(cfgMsgOff,  sizeof(cfgMsgOff));

  if (apPass.length() == 0) {
    // Generate a random 8-char AP password on first boot and persist it
    static const char charset[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789"; // omit I, O, 0, 1
    char newPass[9];
    for (int i = 0; i < 8; i++)
      newPass[i] = charset[esp_random() % (sizeof(charset) - 1)];
    newPass[8] = '\0';
    prefs.begin("tgcfg", false);
    prefs.putString("apPass", newPass);
    prefs.end();
    apPass = newPass;
    Serial.printf("[CFG] Generated new AP password: %s\n", newPass);
  }
  apPass.toCharArray(cfgApPass, sizeof(cfgApPass));
  cfQueueUrl.toCharArray(cfgCfQueueUrl, sizeof(cfgCfQueueUrl));
  cfApiToken.toCharArray(cfgCfApiToken, sizeof(cfgCfApiToken));
  cfSvcName.toCharArray(cfgCfSvcName,  sizeof(cfgCfSvcName));

  Serial.printf("[CFG] wifiSsid=%s  botToken=%s  chatIds=%s  btnPin=%u  blDimMs=%u  blFull=%u  blDim=%u\n",
                cfgWifiSsid, cfgBotToken, cfgChatIds, cfgBtnPin, cfgBlDimMs, cfgBlFull, cfgBlDim);
  Serial.printf("[CFG] msgOn=%s  msgOff=%s\n", cfgMsgOn, cfgMsgOff);
  loadExtras();
}

void saveConfig(const char* wifiSsid, const char* wifiPass,
                const char* token, const char* chatId,
                const char* msgOn, const char* msgOff,
                uint8_t btnPin, uint32_t blDimMs,
                uint8_t blFull, uint8_t blDim,
                const char* cfQueueUrl, const char* cfApiToken,
                uint32_t cfQueueSec, const char* cfSvcName) {
  prefs.begin("tgcfg", /*readOnly=*/false);
  prefs.putString("wifiSsid",  wifiSsid);
  prefs.putString("wifiPass",  wifiPass);
  prefs.putString("botToken",  token);
  prefs.putString("chatId",    chatId);
  prefs.putString("msgOn",     msgOn);
  prefs.putString("msgOff",    msgOff);
  prefs.putUInt("btnPin",      btnPin);
  prefs.putUInt("blDimMs",     blDimMs);
  prefs.putUInt("blFull",      blFull);
  prefs.putUInt("blDim",       blDim);
  prefs.putString("cfQueueUrl", cfQueueUrl);
  prefs.putString("cfApiToken", cfApiToken);
  prefs.putUInt("cfQueueSec",   cfQueueSec);
  prefs.putString("cfSvcName",  cfSvcName);
  prefs.end();
  Serial.printf("[CFG] Saved wifiSsid=%s  botToken=%s  chatId=%s  btnPin=%u  blDimMs=%u  blFull=%u  blDim=%u\n",
                wifiSsid, token, chatId, btnPin, blDimMs, blFull, blDim);
  Serial.printf("[CFG] Saved msgOn=%s  msgOff=%s\n", msgOn, msgOff);
  Serial.printf("[CFG] Saved cfQueueUrl=%s  cfQueueSec=%u  cfSvcName=%s\n",
                cfQueueUrl, cfQueueSec, cfSvcName);
}

// ─────────────────────────────────────────────
// Web server — config page
// ─────────────────────────────────────────────

static const char CONFIG_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Presence Display — Config</title>
<style>
  body{font-family:sans-serif;background:#111;color:#eee;display:flex;
       justify-content:center;align-items:center;min-height:100vh;margin:0}
  .card{background:#1e1e1e;border-radius:12px;padding:2rem;width:min(380px,90vw);
        box-shadow:0 4px 24px #0006}
  h1{margin:0 0 .25rem;font-size:1.3rem;color:#4af}
  h2{margin:.5rem 0 1rem;font-size:.9rem;color:#666;font-weight:normal;
     border-bottom:1px solid #333;padding-bottom:.5rem}
  label{display:block;margin-bottom:.3rem;font-size:.85rem;color:#aaa}
  .hint{font-size:.75rem;color:#555;margin-top:-.1rem;margin-bottom:1rem}
  input,textarea{width:100%;box-sizing:border-box;padding:.6rem .8rem;border-radius:6px;
        border:1px solid #444;background:#111;color:#eee;font-size:.95rem;margin-bottom:.4rem}
  input:focus,textarea:focus{outline:none;border-color:#4af}
  textarea{resize:vertical;font-family:monospace;font-size:.85rem}
  .row{display:flex;gap:.75rem}
  .row input{margin-bottom:.4rem}
  .mb{margin-bottom:1.2rem}
  button{width:100%;padding:.75rem;border:none;border-radius:6px;margin-top:.8rem;
         background:#1a6fb5;color:#fff;font-size:1rem;cursor:pointer}
  button:hover{background:#2280cc}
</style>
</head>
<body>
<div class="card">
  <h1>&#9881; Device Config</h1>
  <form method="POST" action="/save">
    <h2>WiFi</h2>
    <label for="wssid">SSID</label>
    <input id="wssid" name="wifiSsid" type="text" autocomplete="off"
           placeholder="MyNetwork" value="%WIFISSID%">
    <p class="hint">Takes effect after restart</p>
    <label for="wpass">Password</label>
    <input id="wpass" name="wifiPass" type="password" autocomplete="off"
           placeholder="&#x2022;&#x2022;&#x2022;&#x2022;&#x2022;&#x2022;&#x2022;&#x2022;" value="%WIFIPASS%" class="mb">

    <h2>Telegram</h2>
    <label for="tok">Bot Token</label>
    <input id="tok" name="botToken" type="text" autocomplete="off"
           placeholder="1234567890:AAB..." value="%TOKEN%">
    <p class="hint">Obtain from @BotFather on Telegram</p>
    <label for="cid">Chat IDs (one per line)</label>
    <textarea id="cid" name="chatId" rows="3" autocomplete="off"
              placeholder="123456789&#10;-987654321&#10;-1001234567890">%CHATID%</textarea>
    <p class="hint">Enter one chat ID per line — group IDs start with -, channel IDs start with -100</p>
    <label for="mon">Open message</label>
    <input id="mon" name="msgOn" type="text" autocomplete="off"
           placeholder="&#x1F7E2; Place is now open!" value="%MSGON%">
    <p class="hint">Sent when toggled to OPEN — emoji supported</p>
    <label for="moff">Closed message</label>
    <input id="moff" name="msgOff" type="text" autocomplete="off"
           placeholder="&#x1F534; Place is closed" value="%MSGOFF%" class="mb">
    <p class="hint">Sent when toggled to CLOSED — emoji supported</p>

    <h2>Hardware</h2>
    <div class="row">
      <div style="flex:1">
        <label for="btn">Button GPIO pin</label>
        <input id="btn" name="btnPin" type="number" min="0" max="39"
               value="%BTNPIN%" class="mb">
      </div>
      <div style="flex:1">
        <label for="dim">Dim after (seconds)</label>
        <input id="dim" name="blDimSec" type="number" min="5" max="3600"
               value="%BLDIMSEC%" class="mb">
      </div>
    </div>
    <div class="row">
      <div style="flex:1">
        <label for="blfull">Backlight full (0-255)</label>
        <input id="blfull" name="blFull" type="number" min="0" max="255"
               value="%BLFULL%" class="mb">
      </div>
      <div style="flex:1">
        <label for="bldim">Backlight dim (0-255)</label>
        <input id="bldim" name="blDim" type="number" min="0" max="255"
               value="%BLDIM%" class="mb">
      </div>
    </div>

    <h2>Cloudflare Queue</h2>
    <label for="cfsvc">Service name</label>
    <input id="cfsvc" name="cfSvcName" type="text" autocomplete="off"
           placeholder="presence-display" value="%CFSVNAME%">
    <p class="hint">Identifies this device in queue messages — useful when multiple devices share one queue</p>
    <label for="cfurl">Queue URL</label>
    <input id="cfurl" name="cfQueueUrl" type="text" autocomplete="off"
           placeholder="https://api.cloudflare.com/client/v4/accounts/.../queues/.../messages/batch"
           value="%CFQUEUEURL%">
    <p class="hint">Leave blank to disable. Paste full endpoint URL from CF dashboard.</p>
    <label for="cftoken">API Token</label>
    <input id="cftoken" name="cfApiToken" type="password" autocomplete="off"
           placeholder="CF API token with Queue write permission" value="%CFAPITOKEN%">
    <p class="hint">Create at dash.cloudflare.com &rarr; My Profile &rarr; API Tokens</p>
    <label for="cfinterval">Publish interval (seconds)</label>
    <input id="cfinterval" name="cfQueueSec" type="number" min="10" max="3600"
           value="%CFQUEUESEC%" class="mb">
    <p class="hint">How often to periodically push status (10&ndash;3600 s). Also sent immediately on toggle.</p>

    <h2>Kunz extras</h2>
    <label for="kxp">Printers on the idle screen (Name=host, one per line, max 3)</label>
    <textarea id="kxp" name="kxPrinters" rows="3" autocomplete="off">%KXPRINTERS%</textarea>
    <p class="hint">Mainsail/Moonraker hosts on this network, e.g. Trident=trident.kunz.im</p>
    <label for="kxc">Closing message</label>
    <textarea id="kxc" name="kxMessage" rows="3" maxlength="199" autocomplete="off">%KXMESSAGE%</textarea>
    <p class="hint">Shown when the switch goes to CLOSED, below live warnings for printers still running or hot. Wraps to fit; a new line starts a new line.</p>
    <label for="kxr">Still-open reminder at (hour 0&ndash;23, empty = off)</label>
    <input id="kxr" name="kxRemindHr" type="number" min="0" max="23" value="%KXREMINDHR%" class="mb">
    <p class="hint">If still OPEN at this hour: the screen blinks and the first chat gets &ldquo;still open?&rdquo;</p>

    <button type="submit">Save &amp; Restart</button>
  </form>
  <p class="hint">Firmware %KUNZFW% &middot; <a href="/update">update over Wi-Fi</a></p>
</div>
</body>
</html>)rawhtml";

void handleConfigRoot() {
  String page = FPSTR(CONFIG_HTML);
  page.replace("%KUNZFW%", KUNZ_FW);
  page.replace("%WIFISSID%", String(cfgWifiSsid));
  page.replace("%WIFIPASS%", String(cfgWifiPass));
  page.replace("%TOKEN%",   String(cfgBotToken));
  { String ids = String(cfgChatIds); ids.replace(",", "\n"); page.replace("%CHATID%", ids); }
  page.replace("%MSGON%",   String(cfgMsgOn));
  page.replace("%MSGOFF%",  String(cfgMsgOff));
  page.replace("%BTNPIN%",  String(cfgBtnPin));
  page.replace("%BLDIMSEC%", String(cfgBlDimMs / 1000));
  page.replace("%BLFULL%",     String(cfgBlFull));
  page.replace("%BLDIM%",      String(cfgBlDim));
  page.replace("%CFSVNAME%",   String(cfgCfSvcName));
  page.replace("%CFQUEUEURL%", String(cfgCfQueueUrl));
  page.replace("%CFAPITOKEN%", String(cfgCfApiToken));
  page.replace("%CFQUEUESEC%", String(cfgCfQueueSec));
  page.replace("%KXPRINTERS%",  String(cfgPrinters));
  page.replace("%KXMESSAGE%", String(cfgCloseMsg));
  page.replace("%KXREMINDHR%",  cfgRemindHour >= 0 ? String(cfgRemindHour) : String(""));
  webServer.send(200, "text/html", page);
}

void handleConfigSave() {
  if (!webServer.hasArg("wifiSsid") || !webServer.hasArg("wifiPass") ||
      !webServer.hasArg("botToken") || !webServer.hasArg("chatId") ||
      !webServer.hasArg("msgOn")    || !webServer.hasArg("msgOff") ||
      !webServer.hasArg("btnPin")   || !webServer.hasArg("blDimSec") ||
      !webServer.hasArg("blFull")   || !webServer.hasArg("blDim")   ||
      !webServer.hasArg("cfQueueSec")) {
    webServer.send(400, "text/plain", "Missing fields");
    return;
  }

  String wifiSsid   = webServer.arg("wifiSsid");
  String wifiPass   = webServer.arg("wifiPass");
  String token      = webServer.arg("botToken");
  String msgOn      = webServer.arg("msgOn");
  String msgOff     = webServer.arg("msgOff");
  String btnPinS    = webServer.arg("btnPin");
  String dimSecS    = webServer.arg("blDimSec");
  String blFullS    = webServer.arg("blFull");
  String blDimS     = webServer.arg("blDim");
  String cfQueueUrl  = webServer.hasArg("cfQueueUrl") ? webServer.arg("cfQueueUrl") : "";
  String cfApiToken  = webServer.hasArg("cfApiToken") ? webServer.arg("cfApiToken") : "";
  String cfQueueSecS = webServer.arg("cfQueueSec");
  String cfSvcName   = webServer.hasArg("cfSvcName")  ? webServer.arg("cfSvcName")  : DEFAULT_CF_SVC_NAME;
  wifiSsid.trim(); wifiPass.trim();
  token.trim(); msgOn.trim(); msgOff.trim();
  btnPinS.trim(); dimSecS.trim(); blFullS.trim(); blDimS.trim();
  cfQueueUrl.trim(); cfApiToken.trim(); cfQueueSecS.trim(); cfSvcName.trim();
  if (cfSvcName.length() == 0) cfSvcName = DEFAULT_CF_SVC_NAME;

  // Normalize textarea: CRLF/CR → comma-separated, skip blank lines
  String chatIdRaw = webServer.arg("chatId");
  chatIdRaw.replace("\r\n", "\n");
  chatIdRaw.replace("\r", "\n");
  String chatId = "";
  int pos = 0;
  while (pos <= (int)chatIdRaw.length()) {
    int nl = chatIdRaw.indexOf('\n', pos);
    String line = chatIdRaw.substring(pos, nl == -1 ? chatIdRaw.length() : nl);
    line.trim();
    if (line.length() > 0) {
      if (chatId.length() > 0) chatId += ",";
      chatId += line;
    }
    if (nl == -1) break;
    pos = nl + 1;
  }

  if (wifiSsid.length() == 0 ||
      token.length() == 0 || chatId.length() == 0 ||
      msgOn.length() == 0  || msgOff.length() == 0 ||
      btnPinS.length() == 0 || dimSecS.length() == 0 ||
      blFullS.length() == 0 || blDimS.length() == 0) {
    webServer.send(400, "text/plain", "Fields must not be empty (WiFi password may be blank)");
    return;
  }
  if (cfQueueUrl.length() > 0 && cfApiToken.length() == 0) {
    webServer.send(400, "text/plain", "API Token required when Queue URL is set");
    return;
  }
  if (wifiSsid.length() >= sizeof(cfgWifiSsid) || wifiPass.length() >= sizeof(cfgWifiPass) ||
      token.length() >= sizeof(cfgBotToken) || chatId.length() >= sizeof(cfgChatIds) ||
      msgOn.length() >= sizeof(cfgMsgOn)    || msgOff.length() >= sizeof(cfgMsgOff) ||
      cfQueueUrl.length() >= sizeof(cfgCfQueueUrl) || cfApiToken.length() >= sizeof(cfgCfApiToken) ||
      cfSvcName.length() >= sizeof(cfgCfSvcName)) {
    webServer.send(400, "text/plain", "Value too long");
    return;
  }

  int btnPin    = btnPinS.toInt();
  int dimSec    = dimSecS.toInt();
  int blFull    = blFullS.toInt();
  int blDim     = blDimS.toInt();
  int cfQueueSec = cfQueueSecS.length() > 0 ? cfQueueSecS.toInt() : DEFAULT_CF_QUEUE_SEC;
  if (btnPin < 0 || btnPin > 39) {
    webServer.send(400, "text/plain", "Button GPIO must be 0-39");
    return;
  }
  if (dimSec < 5 || dimSec > 3600) {
    webServer.send(400, "text/plain", "Dim timeout must be 5-3600 s");
    return;
  }
  if (blFull < 0 || blFull > 255 || blDim < 0 || blDim > 255) {
    webServer.send(400, "text/plain", "Backlight values must be 0-255");
    return;
  }
  if (blDim >= blFull) {
    webServer.send(400, "text/plain", "Dim brightness must be less than full brightness");
    return;
  }
  if (cfQueueSec < 10 || cfQueueSec > 3600) {
    webServer.send(400, "text/plain", "CF Queue interval must be 10-3600 s");
    return;
  }

  if (webServer.hasArg("kxPrinters") || webServer.hasArg("kxMessage") || webServer.hasArg("kxRemindHr")) {
    String kxr = webServer.arg("kxRemindHr"); kxr.trim();
    int remindHr = kxr.length() ? kxr.toInt() : -1;
    if (remindHr < -1 || remindHr > 23) remindHr = -1;
    saveExtras(webServer.arg("kxPrinters"), webServer.arg("kxMessage"), remindHr);
  }

  saveConfig(wifiSsid.c_str(), wifiPass.c_str(),
             token.c_str(), chatId.c_str(),
             msgOn.c_str(), msgOff.c_str(),
             (uint8_t)btnPin, (uint32_t)(dimSec * 1000),
             (uint8_t)blFull, (uint8_t)blDim,
             cfQueueUrl.c_str(), cfApiToken.c_str(),
             (uint32_t)cfQueueSec, cfSvcName.c_str());

  webServer.send(200, "text/html",
    "<html><head><meta charset='utf-8'>"
    "<style>body{font-family:sans-serif;background:#111;color:#eee;"
    "display:flex;justify-content:center;align-items:center;height:100vh}"
    ".m{text-align:center}.m h2{color:#4d4}</style></head>"
    "<body><div class='m'><h2>&#10003; Saved!</h2>"
    "<p>Restarting device&hellip;</p></div></body></html>");

  delay(800);
  ESP.restart();
}

// ─────────────────────────────────────────────
// Firmware update over Wi-Fi: http://<box>/update
// Upload firmware.bin (.pio/build/cyd/firmware.bin) from a laptop on the Kunz network. ArduinoOTA does not
// work here: the box is on the IoT VLAN, which may not open connections back to other VLANs, and ArduinoOTA
// needs that. Settings (NVS) are kept. Only an app image is accepted (bootloader/partition files are refused),
// and a failed or cut-off upload leaves the running firmware in place.
// ─────────────────────────────────────────────

static const char UPDATE_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Presence box &middot; update</title>
<style>body{font-family:system-ui,sans-serif;background:#0a0b0d;color:#e8e8ea;max-width:520px;margin:30px auto;padding:0 16px}
h2{margin:0 0 8px}p{color:#9a9aa2;line-height:1.45}code{color:#e8e8ea}input,button{font-size:16px;margin:10px 0}
button{background:#ff4dd6;color:#0a0b0d;border:0;padding:10px 18px;font-weight:700;cursor:pointer}
progress{width:100%;height:18px}a{color:#ff4dd6}#s{color:#e8e8ea}</style></head><body>
<h2>Firmware update</h2>
<p>Running <b>%KUNZFW%</b>. Pick a <code>firmware.bin</code> built for this box (PlatformIO: <code>.pio/build/cyd/firmware.bin</code>). Settings are kept. The box restarts when it is done (about 30 s).</p>
<form id="f" method="POST" action="/update" enctype="multipart/form-data">
<input type="file" name="firmware" accept=".bin" required><br><button>Upload</button></form>
<progress id="p" value="0" max="100" hidden></progress><p id="s"></p>
<p><a href="/">&larr; settings</a></p>
<script>
document.getElementById('f').onsubmit=function(e){e.preventDefault();
 var x=new XMLHttpRequest(),p=document.getElementById('p'),s=document.getElementById('s');
 p.hidden=false;s.textContent='Uploading...';
 x.upload.onprogress=function(e){if(e.lengthComputable)p.value=e.loaded*100/e.total;};
 x.onload=function(){s.textContent=x.responseText;if(x.status==200)setTimeout(function(){location.href='/update';},30000);};
 x.onerror=function(){s.textContent='Upload failed: the connection dropped. The box keeps its current firmware.';};
 x.open('POST','/update');x.send(new FormData(this));};
</script></body></html>)rawhtml";

bool   otaWebOk    = false;
size_t otaWebBytes = 0;
String otaWebErr   = "";

void handleUpdatePage() {
  String page = FPSTR(UPDATE_HTML);
  page.replace("%KUNZFW%", String(KUNZ_FW) + " (built " __DATE__ " " __TIME__ ")");
  webServer.send(200, "text/html", page);
}

void otaWebFail(const String& why) {
  if (Update.isRunning()) Update.abort();
  if (otaWebOk) Serial.printf("[OTA] web update refused: %s\n", why.c_str());
  otaWebOk = false;
  if (!otaWebErr.length()) otaWebErr = why;
}

void handleUpdateUpload() {
  HTTPUpload& up = webServer.upload();
  if (up.status == UPLOAD_FILE_START) {
    Serial.printf("[OTA] web upload: %s\n", up.filename.c_str());
    otaInProgress = true;
    otaWebBytes = 0;
    otaWebErr = "";
    otaWebOk = Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH);
    if (!otaWebOk) otaWebErr = String("cannot start: ") + Update.errorString();
    ledcWrite(BL_PWM_CHANNEL, cfgBlFull);
    dimmed = false;
    drawSplash("Updating firmware...");
  } else if (up.status == UPLOAD_FILE_WRITE) {
    // an app image has the app descriptor magic 0xABCD5432 at offset 32 (bootloader.bin does not)
    if (otaWebOk && otaWebBytes == 0 &&
        (up.currentSize < 36 || up.buf[0] != 0xE9 || up.buf[32] != 0x32 || up.buf[33] != 0x54 ||
         up.buf[34] != 0xCD || up.buf[35] != 0xAB))
      otaWebFail("not an app firmware.bin for this box");
    if (otaWebOk && Update.write(up.buf, up.currentSize) != up.currentSize)
      otaWebFail(String("write failed: ") + Update.errorString());
    size_t before = otaWebBytes;
    otaWebBytes += up.currentSize;
    if (otaWebOk && otaWebBytes / 65536 != before / 65536) {
      char b[24]; snprintf(b, sizeof(b), "%u KB", (unsigned)(otaWebBytes / 1024));
      tft.setTextSize(1);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
      tft.fillRect(0, 140, SCREEN_W, 20, TFT_BLACK);
      tft.drawString(b, SCREEN_W / 2, 150, 2);
      tft.setTextDatum(TL_DATUM);
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (otaWebOk && otaWebBytes < 300000) otaWebFail("file too small for this box's firmware");
    if (otaWebOk && !Update.end(true)) otaWebFail(String("check failed: ") + Update.errorString());
    Serial.printf("[OTA] web upload %u bytes: %s\n", (unsigned)otaWebBytes, otaWebOk ? "OK" : otaWebErr.c_str());
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    otaWebFail("upload cut off");
  }
}

void handleUpdateDone() {
  webServer.sendHeader("Connection", "close");
  if (otaWebOk && otaWebBytes > 0) {
    webServer.send(200, "text/plain", "Update OK (" + String((unsigned)(otaWebBytes / 1024)) +
                   " KB). The box restarts now; this page reloads in 30 s.");
    drawSplash("Update OK, restarting...");
    delay(1000);
    ESP.restart();
  }
  String why = otaWebErr.length() ? otaWebErr : String("no file received");
  webServer.send(400, "text/plain", "Update FAILED: " + why + ". The box keeps its current firmware.");
  otaWebOk = false;
  otaInProgress = false;
  exitToMain();
}

void setupWebServer() {
  webServer.on("/",     HTTP_GET,  handleConfigRoot);
  webServer.on("/save", HTTP_POST, handleConfigSave);
  webServer.on("/update", HTTP_GET,  handleUpdatePage);
  webServer.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  webServer.begin();
  Serial.printf("[WEB] Config server at http://%s/\n",
                WiFi.localIP().toString().c_str());
}

// ─────────────────────────────────────────────
// OTA
// ─────────────────────────────────────────────

void setupOTA() {
  ArduinoOTA.setHostname("presence-display");

  ArduinoOTA.onStart([]() {
    otaInProgress = true;
    drawSplash("OTA update...");
    Serial.println("[OTA] Start");
  });
  ArduinoOTA.onEnd([]() {
    otaInProgress = false;
    Serial.println("\n[OTA] Done");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("[OTA] %u%%\r", progress * 100 / total);
  });
  ArduinoOTA.onError([](ota_error_t error) {
    otaInProgress = false;
    Serial.printf("[OTA] Error[%u]\n", error);
  });

  ArduinoOTA.begin();
  Serial.println("[OTA] Ready");
}

// ─────────────────────────────────────────────
// Time helpers
// ─────────────────────────────────────────────

bool isTimeValid() {
  return time(nullptr) > 1700000000UL;
}

void getTimeStr(char* buf, size_t len) {
  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  snprintf(buf, len, "%02d:%02d:%02d", t->tm_hour, t->tm_min, t->tm_sec);
}

void getDateStr(char* buf, size_t len) {
  static const char* mon[] = {
    "Jan","Feb","Mar","Apr","May","Jun",
    "Jul","Aug","Sep","Oct","Nov","Dec"
  };
  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  snprintf(buf, len, "%02d %s %04d", t->tm_mday, mon[t->tm_mon], t->tm_year + 1900);
}

void formatElapsed(unsigned long totalSec, char* buf, size_t len) {
  unsigned long s = totalSec % 60;
  unsigned long m = (totalSec / 60) % 60;
  unsigned long h = (totalSec / 3600) % 24;
  unsigned long d = totalSec / 86400;

  if (d > 0)
    snprintf(buf, len, "%lud %02luh %02lum %02lus", d, h, m, s);
  else if (h > 0)
    snprintf(buf, len, "%luh %02lum %02lus", h, m, s);
  else
    snprintf(buf, len, "%02lum %02lus", m, s);
}

// ─────────────────────────────────────────────
// Touch helper
// ─────────────────────────────────────────────

void getTouchXY(int& sx, int& sy) {
  TS_Point p = ts.getPoint();
  sx = map(p.x, TOUCH_MIN_X, TOUCH_MAX_X, 0, SCREEN_W);
  sy = map(p.y, TOUCH_MIN_Y, TOUCH_MAX_Y, 0, SCREEN_H);
  sx = constrain(sx, 0, SCREEN_W - 1);
  sy = constrain(sy, 0, SCREEN_H - 1);
}

// ─────────────────────────────────────────────
// Display — full static frame (drawn on boot or after toggle)
// ─────────────────────────────────────────────

void drawFrame(bool state) {
  tft.fillScreen(COL_BG);

  // Top bar
  tft.fillRect(0, 0, SCREEN_W, Y_TOPBAR_H, COL_TOPBAR);
  tft.drawFastHLine(0, Y_TOPBAR_H - 1, SCREEN_W, TFT_DARKGREY);

  // Separator line above elapsed
  tft.drawFastHLine(10, Y_ELAPSED_TOP - 4, SCREEN_W - 20, 0x2104);

  // State badge
  uint16_t badgeCol = state ? COL_ON_BADGE : COL_OFF_BADGE;
  tft.fillRoundRect(10, Y_BADGE_TOP, SCREEN_W - 20, Y_BADGE_H, 10, badgeCol);
  tft.drawRoundRect(10, Y_BADGE_TOP, SCREEN_W - 20, Y_BADGE_H, 10,
                    state ? TFT_GREEN : TFT_DARKGREY);
  tft.setTextSize(4);
  const char* label = state ? "OPEN" : "CLOSE";
  int tw = tft.textWidth(label);
  tft.setTextColor(TFT_WHITE, badgeCol);
  tft.setCursor((SCREEN_W - tw) / 2, Y_BADGE_TOP + 14);
  tft.print(label);

  // Elapsed label (static prefix)
  tft.setTextSize(1);
  tft.setTextColor(TFT_DARKGREY, COL_BG);
  tft.setCursor(10, Y_ELAPSED_TOP);
  tft.print("Since last toggle:");

  if (state) drawUntilLabel();
  drawPrinterPanel();

  // IP address at bottom — links to web config page
  if (deviceIP.length() > 0) {
    String ipLabel = "Config: http://" + deviceIP + "/";
    tft.setTextSize(1);
    tft.setTextColor(0x3186, COL_BG);   // dim blue-grey
    int iw = tft.textWidth(ipLabel.c_str());
    tft.setCursor((SCREEN_W - iw) / 2, SCREEN_H - 14);
    tft.print(ipLabel);
  }
}

// ─────────────────────────────────────────────
// Display — live zones only (1 Hz, no full redraw)
// ─────────────────────────────────────────────

void invalidateLiveCache() {
  prevTime[0] = prevDate[0] = prevElapsed[0] = '\0';
}

void updateLiveZones() {
  // ── Clock ──────────────────────────────────
  char tStr[12];
  if (ntpSynced && isTimeValid())
    getTimeStr(tStr, sizeof(tStr));
  else
    snprintf(tStr, sizeof(tStr), "--:--:--");

  if (strcmp(tStr, prevTime) != 0) {
    strncpy(prevTime, tStr, sizeof(prevTime));
    tft.fillRect(6, 7, 125, 22, COL_TOPBAR);
    tft.setTextSize(2);
    tft.setTextColor(TFT_CYAN, COL_TOPBAR);
    tft.setCursor(6, 11);
    tft.print(tStr);
  }

  // ── Date ───────────────────────────────────
  char dStr[16];
  if (ntpSynced && isTimeValid())
    getDateStr(dStr, sizeof(dStr));
  else
    dStr[0] = '\0';

  if (strcmp(dStr, prevDate) != 0) {
    strncpy(prevDate, dStr, sizeof(prevDate));
    tft.fillRect(150, 7, SCREEN_W - 156, 22, COL_TOPBAR);
    if (dStr[0]) {
      tft.setTextSize(2);
      tft.setTextColor(TFT_LIGHTGREY, COL_TOPBAR);
      int dw = tft.textWidth(dStr);
      tft.setCursor(SCREEN_W - dw - 6, 11);
      tft.print(dStr);
    }
  }

  // ── Elapsed ────────────────────────────────
  char eStr[32];
  if (toggledAt == 0)
    snprintf(eStr, sizeof(eStr), "unknown");
  else
    formatElapsed((millis() - toggledAt) / 1000, eStr, sizeof(eStr));

  if (strcmp(eStr, prevElapsed) != 0) {
    strncpy(prevElapsed, eStr, sizeof(prevElapsed));
    tft.fillRect(118, Y_ELAPSED_TOP, SCREEN_W - 124, 10, COL_BG);
    tft.setTextSize(1);
    tft.setTextColor(COL_ELAPSED, COL_BG);
    tft.setCursor(118, Y_ELAPSED_TOP);
    tft.print(eStr);
  }
}

// ─────────────────────────────────────────────
// Splash / notification
// ─────────────────────────────────────────────

void drawSplash(const char* msg) {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setTextSize(2);
  int tw = tft.textWidth(msg);
  tft.setCursor((SCREEN_W - tw) / 2, 108);
  tft.print(msg);
  tft.setTextSize(1);
}

void showNotification(const char* msg, uint16_t col) {
  int ny = SCREEN_H - 22;
  tft.fillRoundRect(12, ny, SCREEN_W - 24, 18, 4, col);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, col);
  int tw = tft.textWidth(msg);
  tft.setCursor((SCREEN_W - tw) / 2, ny + 5);
  tft.print(msg);
}

// ─────────────────────────────────────────────
// RGB LED (active LOW)
// ─────────────────────────────────────────────

void setLED(bool on) {
  digitalWrite(LED_RED,   HIGH);
  digitalWrite(LED_BLUE,  HIGH);
  digitalWrite(LED_GREEN, on ? LOW : HIGH);
}

// ─────────────────────────────────────────────
// Telegram helpers
// ─────────────────────────────────────────────

String fetchLastBotMessage() {
  prefs.begin("tgstate", /*readOnly=*/true);
  String saved = prefs.getString("lastMsg", "");
  prefs.end();
  Serial.printf("[TG] fetchLastBotMessage from NVS: \"%s\"\n", saved.c_str());
  return saved;
}

bool sendTelegram(const String& text) {
  Serial.printf("[TG] Sending: %s\n", text.c_str());

  // Iterate over comma-separated chat IDs
  String ids = String(cfgChatIds);
  bool anyOk = false;
  int start = 0;
  while (true) {
    int comma = ids.indexOf(',', start);
    String id = ids.substring(start, comma == -1 ? ids.length() : comma);
    id.trim();
    if (id.length() > 0) {
      if (bot->sendMessage(id.c_str(), text, "")) {
        Serial.printf("[TG] OK → %s\n", id.c_str());
        anyOk = true;
      } else {
        Serial.printf("[TG] FAILED → %s (WiFi=%d)\n", id.c_str(), (int)WiFi.status());
      }
    }
    if (comma == -1) break;
    start = comma + 1;
  }

  if (anyOk) {
    lastSentText = text;
    prefs.begin("tgstate", /*readOnly=*/false);
    prefs.putString("lastMsg", text);
    prefs.putUInt("toggleTime", (uint32_t)time(nullptr));
    prefs.end();
    Serial.println("[TG] State persisted to NVS");
    return true;
  }
  return false;
}

String stateToMsg(bool s) { return s ? String(cfgMsgOn) : String(cfgMsgOff); }

// ─────────────────────────────────────────────
// Cloudflare Queue — HTTP publish
// POST {"messages":[{"body":{"service":"presence-sensor","isOpen":true,"note":"open since 18:05"},"content_type":"json"}]}
// to the queue's .../messages/batch endpoint with Bearer auth.
// kunz.im (vikt-v/kunz-site, queue "kunz-ingest") reads exactly this shape: src/queue/types.ts PresenceSensorMessage
// and writes isOpen + note into its status table, which the site's top bar shows.
// ─────────────────────────────────────────────

bool sendToCloudflareQueue(bool state) {
  if (strlen(cfgCfQueueUrl) == 0) return false;

  StaticJsonDocument<384> doc;
  JsonArray messages = doc.createNestedArray("messages");
  JsonObject msg     = messages.createNestedObject();
  JsonObject body    = msg.createNestedObject("body");
  body["service"] = cfgCfSvcName;            // "presence-sensor" for kunz.im
  body["isOpen"]  = state;                   // kunz.im expects a boolean, not "open"/"closed"
  if (state) {
    // shown in kunz.im's top bar while open: "open until 22:00", "open late" or "open since 18:05"
    body["note"] = currentNote();
  }
  msg["content_type"] = "json";              // Cloudflare accepts "json" or "text"

  String payload;
  serializeJson(doc, payload);

  WiFiClientSecure cfClient;
  cfClient.setInsecure();
  HTTPClient https;
  https.begin(cfClient, cfgCfQueueUrl);
  https.addHeader("Content-Type",  "application/json");
  https.addHeader("Authorization", String("Bearer ") + cfgCfApiToken);
  int code = https.POST(payload);
  https.end();

  Serial.printf("[CF] Queue POST status=%s ts=%u → HTTP %d\n",
                state ? "open" : "closed", (uint32_t)time(nullptr), code);
  return code >= 200 && code < 300;
}

// ─────────────────────────────────────────────
// Kunz extras
//   4. printer status on the idle screen (Moonraker, one printer polled every 10 s)
//   3. "open until …" picker after opening (touch), sent to kunz.im as the note
//   1. last-one-out message after closing, with live warnings for printers still running or hot
//   2. still-open reminder at a set hour (screen + LED blink, Telegram to the first chat)
// Settings live in NVS namespace "kunzx" (printers, closeMsg, remindHr), edited on the config page.
// ─────────────────────────────────────────────

static void copyStr(char* dst, size_t n, String v) { v.replace("\r", ""); v.toCharArray(dst, n); }

void parsePrinters() {
  printerCount = 0;
  String t = String(cfgPrinters);
  int pos = 0;
  while (pos <= (int)t.length() && printerCount < MAX_PRINTERS) {
    int nl = t.indexOf('\n', pos);
    String line = t.substring(pos, nl == -1 ? t.length() : nl);
    line.trim();
    int eq = line.indexOf('=');
    if (eq > 0) {
      String nm = line.substring(0, eq);  nm.trim();
      String host = line.substring(eq + 1); host.trim();
      if (nm.length() && host.length()) {
        PrinterInfo& p = printers[printerCount++];
        memset(&p, 0, sizeof(p));
        copyStr(p.name, sizeof(p.name), nm);
        copyStr(p.host, sizeof(p.host), host);
        strcpy(p.state, "...");
        p.leftMin = -1;
      }
    }
    if (nl == -1) break;
    pos = nl + 1;
  }
}

void loadExtras() {
  prefs.begin("kunzx", /*readOnly=*/true);
  String pr = prefs.getString("printers",  KX_DEFAULT_PRINTERS);
  String cl = prefs.getString("closeMsg", KX_DEFAULT_CLOSEMSG);
  cfgRemindHour = prefs.getInt("remindHr", KX_DEFAULT_REMIND_HR);
  prefs.end();
  copyStr(cfgPrinters,  sizeof(cfgPrinters),  pr);
  copyStr(cfgCloseMsg,  sizeof(cfgCloseMsg),  cl);
  parsePrinters();
  Serial.printf("[KX] %d printers, remind hour %d\n", printerCount, cfgRemindHour);
}

void saveExtras(const String& printersTxt, const String& closeMsgTxt, int remindHr) {
  String pr = printersTxt;  pr.replace("\r", ""); pr.trim();
  String cl = closeMsgTxt;  cl.replace("\r", ""); cl.trim();
  if (pr.length() >= sizeof(cfgPrinters))  pr = pr.substring(0, sizeof(cfgPrinters) - 1);
  if (cl.length() >= sizeof(cfgCloseMsg)) cl = cl.substring(0, sizeof(cfgCloseMsg) - 1);
  prefs.begin("kunzx", /*readOnly=*/false);
  prefs.putString("printers",  pr);
  prefs.putString("closeMsg",  cl);
  prefs.putInt("remindHr",     remindHr);
  prefs.end();
  Serial.printf("[KX] saved printers/closing message, remind hour %d\n", remindHr);
}

// ── printers (Moonraker) ──────────────────────
void pollPrinter(int i) {
  PrinterInfo& p = printers[i];
  p.polled = true;
  WiFiClient client;
  HTTPClient http;
  http.setConnectTimeout(1200);
  http.setTimeout(1500);
  String url = String("http://") + p.host +
    "/printer/objects/query?print_stats=state,print_duration&virtual_sdcard=progress"
    "&extruder=temperature,target&heater_bed=temperature,target";
  if (!http.begin(client, url)) { strcpy(p.state, "offline"); return; }
  int code = http.GET();
  if (code == 200) {
    String body = http.getString();
    StaticJsonDocument<1024> doc;
    if (!deserializeJson(doc, body)) {
      JsonObject st = doc["result"]["status"];
      const char* s = st["print_stats"]["state"] | "unknown";
      strncpy(p.state, s, sizeof(p.state) - 1); p.state[sizeof(p.state) - 1] = '\0';
      float dur  = st["print_stats"]["print_duration"] | 0.0f;
      p.progress = st["virtual_sdcard"]["progress"]    | 0.0f;
      p.nozzle   = st["extruder"]["temperature"]       | 0.0f;
      p.nozzleT  = st["extruder"]["target"]            | 0.0f;
      p.bed      = st["heater_bed"]["temperature"]     | 0.0f;
      p.bedT     = st["heater_bed"]["target"]          | 0.0f;
      p.leftMin  = (p.progress > 0.01f && dur > 60.0f)
                   ? (long)(dur * (1.0f - p.progress) / p.progress / 60.0f) : -1;
    } else {
      strcpy(p.state, "unknown");
    }
  } else if (code == 503) {
    strcpy(p.state, "klipper");     // Moonraker answers, Klipper not ready
  } else {
    strcpy(p.state, "offline");
  }
  http.end();
}

void pollAllPrinters() { for (int i = 0; i < printerCount; i++) pollPrinter(i); }

bool printerBusy(const PrinterInfo& p) { return !strcmp(p.state, "printing") || !strcmp(p.state, "paused"); }
bool printerHot(const PrinterInfo& p)  { return p.nozzle > 50 || p.bed > 45 || p.nozzleT > 0 || p.bedT > 0; }

void fmtLeft(long m, char* buf, size_t n) {
  if (m < 0) buf[0] = '\0';
  else if (m >= 60) snprintf(buf, n, "%ldh%02ld", m / 60, m % 60);
  else snprintf(buf, n, "%ldm", m);
}

void printerStatus(const PrinterInfo& p, char* buf, size_t n, uint16_t& col) {
  char left[12]; fmtLeft(p.leftMin, left, sizeof(left));
  int pct = (int)(p.progress * 100.0f + 0.5f);
  if (!strcmp(p.state, "printing")) {
    if (left[0]) snprintf(buf, n, "%d%%  %s left", pct, left); else snprintf(buf, n, "printing %d%%", pct);
    col = TFT_CYAN;
  } else if (!strcmp(p.state, "paused"))   { snprintf(buf, n, "paused %d%%", pct); col = TFT_YELLOW; }
  else if (!strcmp(p.state, "complete"))   { snprintf(buf, n, printerHot(p) ? "done, cooling" : "done - free"); col = TFT_GREEN; }
  else if (!strcmp(p.state, "standby") || !strcmp(p.state, "cancelled") || !strcmp(p.state, "ready")) {
    if (printerHot(p)) { snprintf(buf, n, "free, heated"); col = COL_WARN; } else { snprintf(buf, n, "free"); col = TFT_GREEN; }
  }
  else if (!strcmp(p.state, "error"))      { snprintf(buf, n, "error"); col = TFT_RED; }
  else if (!strcmp(p.state, "klipper"))    { snprintf(buf, n, "not ready"); col = TFT_RED; }
  else if (!strcmp(p.state, "offline"))    { snprintf(buf, n, "offline"); col = 0xBDF7; }   // light grey: readable on this panel
  else                                     { snprintf(buf, n, "%s", p.state); col = 0xBDF7; }
}

void drawPrinterRow(int i) {
  tft.setTextSize(1);
  if (uiMode != UI_MAIN || i >= printerCount) return;
  int y = Y_PRN_TOP + i * PRN_ROW_H;
  tft.fillRect(8, y, SCREEN_W - 16, PRN_ROW_H - 4, COL_BG);
  char st[32]; uint16_t col = TFT_DARKGREY;
  printerStatus(printers[i], st, sizeof(st), col);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_LIGHTGREY, COL_BG);
  tft.drawString(printers[i].name, 12, y + 3, 2);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(col, COL_BG);
  tft.drawString(st, SCREEN_W - 12, y + 3, 2);
  tft.setTextDatum(TL_DATUM);
}

void drawPrinterPanel() {
  tft.setTextSize(1);
  if (uiMode != UI_MAIN) return;
  for (int i = 0; i < printerCount; i++) drawPrinterRow(i);
}

// ── "open until" ──────────────────────────────
bool clockOk() { return ntpSynced && isTimeValid(); }

time_t todayMidnight() {
  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  return now - (t->tm_hour * 3600 + t->tm_min * 60 + t->tm_sec);
}

bool untilPassed() {
  if (untilKind == UK_NONE || untilKind == UK_LATE || untilEpoch == 0 || !clockOk()) return false;
  return time(nullptr) >= untilEpoch;
}

const char* periodWord(UntilKind k) {
  switch (k) {
    case UK_MORNING:   return "morning";
    case UK_AFTERNOON: return "afternoon";
    case UK_EVENING:   return "evening";
    default:           return "late";
  }
}

String currentNote() {
  if (awayActive) {
    char b[32];
    if (awayAt[0]) snprintf(b, sizeof(b), "back at %s", awayAt);
    else snprintf(b, sizeof(b), "back in %d min", awayMins);
    return b;
  }
  if (!untilPassed()) {
    char b[32];
    switch (untilKind) {
      case UK_TIME:      snprintf(b, sizeof(b), "open until %02d:%02d", untilMin / 60, untilMin % 60); return b;
      case UK_MORNING:   case UK_AFTERNOON: case UK_EVENING:
                         snprintf(b, sizeof(b), "open this %s", periodWord(untilKind)); return b;
      case UK_LATE:      return "open late";
      default: break;
    }
  }
  char note[32] = "open now";
  if (clockOk() && toggledAt != 0) {
    time_t since = time(nullptr) - (time_t)((millis() - toggledAt) / 1000UL);
    struct tm* t = localtime(&since);
    if (t) strftime(note, sizeof(note), "open since %H:%M", t);
  }
  return note;
}

void drawUntilLabel() {
  tft.setTextSize(1);
  char b[24];
  uint16_t col = TFT_WHITE;
  if (awayActive) {
    if (awayAt[0]) snprintf(b, sizeof(b), "back %s", awayAt); else snprintf(b, sizeof(b), "back in %dm", awayMins);
    col = TFT_YELLOW;
  } else if (untilKind == UK_TIME)  snprintf(b, sizeof(b), "until %02d:%02d", untilMin / 60, untilMin % 60);
  else if (untilKind == UK_LATE)    snprintf(b, sizeof(b), "open late");
  else if (untilKind != UK_NONE)    snprintf(b, sizeof(b), "this %s", periodWord(untilKind));
  else return;
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(col, COL_ON_BADGE);
  tft.drawString(b, SCREEN_W - 22, Y_BADGE_TOP + Y_BADGE_H - 20, 2);
  tft.setTextDatum(TL_DATUM);
}

// Times every 2 h starting about 2 h from now (06:00 → 08:00 10:00 12:00; 12:10 → 14:00 16:00 18:00),
// plus the part of the day: morning (to 12:00), afternoon (to 18:00), evening (to 23:00), else late.
void computePickerOptions() {
  pickCount = 0;
  pickPeriod = UK_LATE;
  if (!clockOk()) return;
  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  int nowMin = t->tm_hour * 60 + t->tm_min;
  int first = ((nowMin + 120 + 30) / 60) * 60;         // now + 2 h, to the nearest hour
  time_t mid = todayMidnight();
  for (int i = 0; i < 3; i++) {
    int m = first + i * 120;
    pickMin[i]   = m % 1440;
    pickEpoch[i] = mid + (time_t)m * 60;
    pickCount++;
  }
  int h = t->tm_hour;
  pickPeriod = (h >= 5 && h < 11) ? UK_MORNING : (h >= 11 && h < 16) ? UK_AFTERNOON
             : (h >= 16 && h < 21) ? UK_EVENING : UK_LATE;
  customMin = ((nowMin + 120 + 7) / 15) * 15;         // custom starts at now + 2 h, 15-min steps
}

time_t periodEnd(UntilKind k) {
  time_t mid = todayMidnight();
  switch (k) {
    case UK_MORNING:   return mid + 12 * 3600;
    case UK_AFTERNOON: return mid + 18 * 3600;
    case UK_EVENING:   return mid + 23 * 3600;
    default:           return 0;                        // late: until the switch goes CLOSED
  }
}

String untilTelegram() {
  char b[48];
  switch (untilKind) {
    case UK_TIME:      snprintf(b, sizeof(b), "Open until %02d:%02d \xE2\x8F\xB0", untilMin / 60, untilMin % 60); return b;  // ⏰
    case UK_MORNING:   return "Open this morning \xE2\x98\x80\xEF\xB8\x8F";            // ☀️
    case UK_AFTERNOON: return "Open this afternoon \xF0\x9F\x8C\xA4\xEF\xB8\x8F";      // 🌤️
    case UK_EVENING:   return "Open this evening \xF0\x9F\x8C\x86";                    // 🌆
    case UK_LATE:      return "Open late tonight \xF0\x9F\x8C\x99";                    // 🌙
    default:           return "";
  }
}

// Picker under the OPEN badge:
//   "Open until?"  [14:00] [16:00] [18:00] [afternoon] [custom]     (5 buttons)
//   "Back in..."   [15 min] [30 min] [1 hour] [< back]               (4 buttons; "I'm back" during a break)
#define PK1_W    60
#define PK1_GAP  62
#define PK1_X     6
#define PK_W     70
#define PK_GAP   76
#define PK_Y1   142
#define PK_Y2   202
#define PK_H     34
static const int AWAY_MINS[3] = {15, 30, 60};

void drawButton(int x, int y, int w, int h, const char* lbl, int font, uint16_t border) {
  tft.fillRoundRect(x, y, w, h, 6, 0x18E3);
  tft.drawRoundRect(x, y, w, h, 6, border);
  if (tft.textWidth(lbl, font) > w - 6) font = (font == 4) ? 2 : 1;   // too wide: smaller font
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, 0x18E3);
  tft.drawString(lbl, x + w / 2, y + h / 2 + 1, font);
  tft.setTextDatum(TL_DATUM);
}

void drawPicker() {
  tft.setTextSize(1);
  tft.fillRect(0, Y_ELAPSED_TOP + 12, SCREEN_W, SCREEN_H - (Y_ELAPSED_TOP + 12), COL_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_WHITE, COL_BG);
  tft.drawString("Open until?", 12, PK_Y1 - 18, 2);
  for (int i = 0; i < pickCount; i++) {
    char lbl[8]; snprintf(lbl, sizeof(lbl), "%02d:%02d", pickMin[i] / 60, pickMin[i] % 60);
    drawButton(PK1_X + i * PK1_GAP, PK_Y1, PK1_W, PK_H, lbl, 2, TFT_CYAN);
  }
  drawButton(PK1_X + 3 * PK1_GAP, PK_Y1, PK1_W, PK_H, periodWord(pickPeriod), 2, TFT_CYAN);
  if (clockOk()) drawButton(PK1_X + 4 * PK1_GAP, PK_Y1, PK1_W, PK_H, "custom", 2, TFT_LIGHTGREY);
  tft.setTextColor(TFT_WHITE, COL_BG);
  tft.drawString("Back in...", 12, PK_Y2 - 18, 2);
  drawButton(10 + 0 * PK_GAP, PK_Y2, PK_W, PK_H, "15 min", 2, TFT_YELLOW);
  drawButton(10 + 1 * PK_GAP, PK_Y2, PK_W, PK_H, "30 min", 2, TFT_YELLOW);
  drawButton(10 + 2 * PK_GAP, PK_Y2, PK_W, PK_H, "1 hour", 2, TFT_YELLOW);
  drawButton(10 + 3 * PK_GAP, PK_Y2, PK_W, PK_H, awayActive ? "I'm back" : "< back", 2,
             awayActive ? TFT_GREEN : TFT_LIGHTGREY);
}

// Custom time: [cancel] [ 21:30 ] [OK]  /  [-1h] [-15m] [+15m] [+1h]
#define CU_Y1 142
#define CU_Y2 196
#define CU_H   38

void drawCustomTime() {
  tft.setTextSize(1);
  tft.fillRoundRect(96, CU_Y1, 128, CU_H, 6, COL_TOPBAR);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, COL_TOPBAR);
  char b[8]; snprintf(b, sizeof(b), "%02d:%02d", (customMin / 60) % 24, customMin % 60);
  tft.drawString(b, 160, CU_Y1 + CU_H / 2 + 1, 4);
  tft.setTextDatum(TL_DATUM);
}

void drawCustom() {
  tft.setTextSize(1);
  tft.fillRect(0, Y_ELAPSED_TOP + 12, SCREEN_W, SCREEN_H - (Y_ELAPSED_TOP + 12), COL_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_WHITE, COL_BG);
  tft.drawString("Open until (set the time)", 12, CU_Y1 - 18, 2);
  drawButton(10,  CU_Y1, 78, CU_H, "cancel", 2, TFT_LIGHTGREY);
  drawButton(232, CU_Y1, 78, CU_H, "OK", 4, TFT_GREEN);
  drawCustomTime();
  const char* adj[4] = {"-1h", "-15m", "+15m", "+1h"};
  for (int i = 0; i < 4; i++) drawButton(10 + i * PK_GAP, CU_Y2, PK_W, CU_H, adj[i], 4, TFT_CYAN);
}

void exitToMain() {
  uiMode = UI_MAIN;
  setLED(toggleState);
  ledcWrite(BL_PWM_CHANNEL, cfgBlFull);
  dimmed = false;
  lastActivityAt = millis();
  drawFrame(toggleState);
  invalidateLiveCache();
  updateLiveZones();
}

void enterPicker() {
  computePickerOptions();
  uiMode = UI_PICKER;
  uiModeAt = millis();
  drawPicker();
}

// Telegram + kunz.im after a choice; shows "Sending…" / "Sent!" on the main screen
void announce(const String& tg) {
  exitToMain();
  if (tg.length()) {
    showNotification("Sending to Telegram...", TFT_NAVY);
    bool ok = sendTelegramAllChats(tg);
    showNotification(ok ? "Sent!" : "Send failed!", ok ? 0x0340 : TFT_MAROON);
    delay(900);
    drawFrame(toggleState); invalidateLiveCache(); updateLiveZones();
  }
  if (strlen(cfgCfQueueUrl) > 0) sendToCloudflareQueue(true);
}

void chooseUntil(UntilKind k, int minOfDay, time_t epoch) {
  untilKind  = k;
  untilMin   = minOfDay;
  untilEpoch = epoch;
  awayActive = false;                          // choosing a closing time means someone is here
  Serial.printf("[KX] %s\n", currentNote().c_str());
  announce(untilTelegram());
}

void pickerTouch(int x, int y) {
  bool row1 = y >= PK_Y1 - 6 && y <= PK_Y1 + PK_H + 6;
  bool row2 = y >= PK_Y2 - 6 && y <= PK_Y2 + PK_H + 6;

  if (row1) {
    int idx = (x - PK1_X) / PK1_GAP;
    if (idx < 0 || idx > 4) return;
    if (idx < 3) { if (idx >= pickCount) return; chooseUntil(UK_TIME, pickMin[idx], pickEpoch[idx]); }
    else if (idx == 3) chooseUntil(pickPeriod, 0, periodEnd(pickPeriod));
    else if (clockOk()) { uiMode = UI_CUSTOM; uiModeAt = millis(); drawCustom(); }
  } else if (row2) {
    int idx = (x - 10) / PK_GAP;
    if (idx < 0 || idx > 3) return;
    if (idx == 3) {                             // "< back" closes the picker; "I'm back" ends the break
      if (!awayActive) { exitToMain(); return; }
      awayActive = false;
      Serial.println("[KX] back from break");
      announce("Back \xF0\x9F\x91\x8B");                                                   // 👋
      return;
    }
    awayMins = AWAY_MINS[idx];
    awayUntilMs = millis() + (unsigned long)awayMins * 60000UL;
    awayActive = true;
    awayAt[0] = '\0';
    if (clockOk()) {
      time_t back = time(nullptr) + awayMins * 60;
      struct tm* t = localtime(&back);
      if (t) strftime(awayAt, sizeof(awayAt), "%H:%M", t);
    }
    Serial.printf("[KX] %s\n", currentNote().c_str());
    char b[64];
    if (awayAt[0]) snprintf(b, sizeof(b), "Stepped out, back at %s \xE2\x8F\xB3", awayAt);           // ⏳
    else snprintf(b, sizeof(b), "Stepped out, back in %d min \xE2\x8F\xB3", awayMins);
    announce(b);
  }
}

void customTouch(int x, int y) {
  uiModeAt = millis();
  if (y >= CU_Y1 - 6 && y <= CU_Y1 + CU_H + 6) {
    if (x < 92) { uiMode = UI_PICKER; drawPicker(); return; }            // cancel → back to the picker
    if (x > 228) {                                                         // OK
      chooseUntil(UK_TIME, customMin % 1440, todayMidnight() + (time_t)customMin * 60);
      return;
    }
  } else if (y >= CU_Y2 - 6 && y <= CU_Y2 + CU_H + 6) {
    static const int delta[4] = {-60, -15, 15, 60};
    int idx = (x - 10) / PK_GAP;
    if (idx < 0 || idx > 3) return;
    time_t now = time(nullptr);
    struct tm* t = localtime(&now);
    int nowMin = t->tm_hour * 60 + t->tm_min;
    customMin += delta[idx];
    if (customMin < nowMin + 15) customMin = ((nowMin + 15 + 14) / 15) * 15;   // at least 15 min ahead
    if (customMin > nowMin + 24 * 60) customMin = nowMin + 24 * 60;           // at most a day ahead
    drawCustomTime();
  }
}

// ── last-one-out message ──────────────────────
// After switching to CLOSED: live printer warnings, then the closing message (plain text, wrapped).
bool closingWarn = false;

// Shorten s with "..." until it fits maxW pixels in the given font.
String fitWidth(String s, int font, int maxW) {
  if (tft.textWidth(s, font) <= maxW) return s;
  while (s.length() > 1 && tft.textWidth(s + "...", font) > maxW) s.remove(s.length() - 1);
  s.trim();
  return s + "...";
}

// Word-wrap text into lines of at most maxW pixels; a newline starts a new line.
// Returns the number of lines, or maxLines + 1 when it needs more than maxLines.
int wrapText(const String& text, int font, int maxW, String* out, int maxLines) {
  int n = 0, pos = 0;
  while (pos <= (int)text.length()) {
    int nl = text.indexOf('\n', pos);
    String para = text.substring(pos, nl == -1 ? text.length() : nl);
    para.trim();
    String line = "";
    int w = 0;
    while (w < (int)para.length()) {
      int sp = para.indexOf(' ', w);
      String word = para.substring(w, sp == -1 ? para.length() : sp);
      w = (sp == -1) ? para.length() : sp + 1;
      if (!word.length()) continue;
      String test = line.length() ? line + " " + word : word;
      if (line.length() && tft.textWidth(test, font) > maxW) {
        if (n >= maxLines) return maxLines + 1;
        out[n++] = line;
        line = word;
      } else {
        line = test;
      }
    }
    if (n >= maxLines) return maxLines + 1;
    out[n++] = line;
    if (nl == -1) break;
    pos = nl + 1;
  }
  return n;
}

void drawClosing() {
  tft.setTextSize(1);                       // the splash and the clock leave size 2 behind
  tft.fillScreen(COL_BG);
  // printer warnings first
  String warn[MAX_PRINTERS]; bool busy[MAX_PRINTERS]; int nw = 0;
  for (int i = 0; i < printerCount; i++) {
    const PrinterInfo& p = printers[i];
    char b[64], left[12];
    fmtLeft(p.leftMin, left, sizeof(left));
    if (printerBusy(p)) {
      if (left[0]) snprintf(b, sizeof(b), "! %s printing %d%%, %s left", p.name, (int)(p.progress * 100 + 0.5f), left);
      else snprintf(b, sizeof(b), "! %s still printing", p.name);
      busy[nw] = true; warn[nw++] = b;
    } else if (printerHot(p)) {
      snprintf(b, sizeof(b), "! %s still hot: %dC / bed %dC", p.name, (int)p.nozzle, (int)p.bed);
      busy[nw] = false; warn[nw++] = b;
    }
  }
  closingWarn = nw > 0;
  uint16_t barCol = closingWarn ? TFT_MAROON : COL_TOPBAR;
  tft.fillRect(0, 0, SCREEN_W, 34, barCol);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_WHITE, barCol);
  tft.drawString("Last one out?", 10, 5, 4);

  const int maxW = SCREEN_W - 24;
  int y = 42;
  if (nw == 0) {
    tft.setTextColor(TFT_GREEN, COL_BG);
    tft.drawString(printerCount ? "Printers: idle and cool" : "Check the printers are off", 12, y, 2);
    y += 20;
  } else {
    for (int i = 0; i < nw; i++) {
      tft.setTextColor(busy[i] ? TFT_RED : COL_WARN, COL_BG);
      tft.drawString(fitWidth(warn[i], 2, maxW), 12, y, 2);
      y += 19;
    }
  }
  y += 10;

  // the message: big font when it fits, else the small one
  const int bottom = SCREEN_H - 40;
  String lines[10];
  int font = 4, lh = 28;
  int n = wrapText(String(cfgCloseMsg), font, maxW, lines, 10);
  if (n > 10 || y + n * lh > bottom) {
    font = 2; lh = 20;
    n = wrapText(String(cfgCloseMsg), font, maxW, lines, 10);
    if (n > 10) n = 10;
  }
  tft.setTextColor(TFT_WHITE, COL_BG);
  for (int i = 0; i < n && y + lh <= bottom + 4; i++, y += lh)
    tft.drawString(fitWidth(lines[i], font, maxW), 12, y, font);

  tft.fillRoundRect(SCREEN_W - 92, SCREEN_H - 34, 82, 28, 6, 0x0340);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, 0x0340);
  tft.drawString("OK", SCREEN_W - 51, SCREEN_H - 20, 2);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_DARKGREY, COL_BG);
  tft.drawString("tap to close", 12, SCREEN_H - 27, 2);
}

void enterClosing() {
  uiMode = UI_CLOSING;
  uiModeAt = millis();
  drawSplash("Checking the printers...");
  pollAllPrinters();
  drawClosing();
}

// Send to every configured chat. Unlike sendTelegram(), this does NOT store the text as the
// last state message (the box restores OPEN/CLOSED from that on boot).
bool sendTelegramAllChats(const String& text) {
  if (!bot) return false;
  String ids = String(cfgChatIds);
  bool anyOk = false;
  int start = 0;
  while (true) {
    int comma = ids.indexOf(',', start);
    String id = ids.substring(start, comma == -1 ? ids.length() : comma);
    id.trim();
    if (id.length() > 0) {
      bool ok = bot->sendMessage(id.c_str(), text, "");
      Serial.printf("[KX] TG %s → %s\n", ok ? "OK" : "FAILED", id.c_str());
      anyOk |= ok;
    }
    if (comma == -1) break;
    start = comma + 1;
  }
  return anyOk;
}

// ── still-open reminder ───────────────────────
bool sendTelegramFirstChat(const String& text) {
  String ids = String(cfgChatIds);
  int comma = ids.indexOf(',');
  String id = ids.substring(0, comma == -1 ? ids.length() : comma);
  id.trim();
  if (!bot || id.length() == 0) return false;
  bool ok = bot->sendMessage(id.c_str(), text, "");
  Serial.printf("[KX] reminder → %s: %s\n", id.c_str(), ok ? "OK" : "FAILED");
  return ok;
}

void drawReminder() {
  tft.setTextSize(1);
  tft.fillScreen(TFT_MAROON);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_MAROON);
  tft.drawString("Still open?", SCREEN_W / 2, 80, 4);
  tft.drawString("If everyone has left,", SCREEN_W / 2, 124, 2);
  tft.drawString("flip the switch to CLOSED.", SCREEN_W / 2, 144, 2);
  tft.setTextColor(TFT_LIGHTGREY, TFT_MAROON);
  tft.drawString("tap to dismiss", SCREEN_W / 2, 200, 1);
  tft.setTextDatum(TL_DATUM);
}

void checkReminder() {
  if (cfgRemindHour < 0 || !toggleState || uiMode != UI_MAIN || !(ntpSynced && isTimeValid())) return;
  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  if (t->tm_hour != cfgRemindHour || t->tm_min >= 30 || remindedYday == t->tm_yday) return;
  remindedYday = t->tm_yday;
  uiMode = UI_REMINDER;
  uiModeAt = millis();
  drawReminder();
  char msg[160];
  snprintf(msg, sizeof(msg), "Still open at %02d:%02d? If everyone has left, please flip the switch at the door to CLOSED.",
           t->tm_hour, t->tm_min);
  sendTelegramFirstChat(msg);
}

// ── glue ──────────────────────────────────────
void handleTouch(int x, int y) {
  switch (uiMode) {
    case UI_PICKER:    pickerTouch(x, y); break;
    case UI_CUSTOM:    customTouch(x, y); break;
    case UI_CLOSING:   exitToMain(); break;
    case UI_REMINDER:  exitToMain(); break;
    case UI_MAIN:
      if (toggleState && y >= Y_BADGE_TOP && y <= Y_BADGE_TOP + Y_BADGE_H) enterPicker();
      break;
  }
}

void onToggled(bool nowOpen) {
  untilKind = UK_NONE;
  awayActive = false;
  if (nowOpen) enterPicker();
  else enterClosing();
}

void kunzExtrasTick() {
  unsigned long now = millis();

  // touch, edge-detected; the first tap on a dimmed screen only wakes it
  static bool wasTouched = false;
  bool touched = ts.touched();
  if (touched && !wasTouched) {
    lastActivityAt = now;
    if (dimmed) {
      ledcWrite(BL_PWM_CHANNEL, cfgBlFull);
      dimmed = false;
    } else {
      int x, y; getTouchXY(x, y);
      handleTouch(x, y);
    }
  }
  wasTouched = touched;

  // views time out back to the main screen; keep the screen awake while one is up
  if (uiMode == UI_PICKER    && now - uiModeAt > 45000UL)  exitToMain();
  if (uiMode == UI_CUSTOM    && now - uiModeAt > 60000UL)  exitToMain();
  if (uiMode == UI_CLOSING   && now - uiModeAt > 120000UL) exitToMain();
  if (uiMode != UI_MAIN) lastActivityAt = now;

  // blink: reminder (screen + red LED), closing message with a printer warning (red LED)
  static unsigned long lastBlink = 0;
  static bool blinkOn = false;
  if ((uiMode == UI_REMINDER || (uiMode == UI_CLOSING && closingWarn)) && now - lastBlink >= 450) {
    lastBlink = now;
    blinkOn = !blinkOn;
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE,  HIGH);
    digitalWrite(LED_RED,   blinkOn ? LOW : HIGH);
    if (uiMode == UI_REMINDER) ledcWrite(BL_PWM_CHANNEL, blinkOn ? cfgBlFull : cfgBlDim);
  }

  // printer status: one printer every 10 s, round robin
  static unsigned long lastPoll = 0;
  static int nextPrinter = 0;
  if (printerCount > 0 && (uiMode == UI_MAIN || uiMode == UI_PICKER || uiMode == UI_CUSTOM) && now - lastPoll >= 10000UL) {
    lastPoll = now;
    int i = nextPrinter;
    nextPrinter = (nextPrinter + 1) % printerCount;
    pollPrinter(i);
    drawPrinterRow(i);
  }

  // the break is over: back to the "until"/"since" text on the screen and on kunz.im
  if (awayActive && (long)(millis() - awayUntilMs) >= 0) {
    awayActive = false;
    if (uiMode == UI_MAIN) { drawFrame(toggleState); invalidateLiveCache(); updateLiveZones(); }
    if (strlen(cfgCfQueueUrl) > 0) sendToCloudflareQueue(true);
  }

  // the "open until" time has passed: back to "open since …" on the screen and on kunz.im
  if (toggleState && untilPassed()) {
    untilKind = UK_NONE;
    if (uiMode == UI_MAIN) { drawFrame(toggleState); invalidateLiveCache(); updateLiveZones(); }
    if (strlen(cfgCfQueueUrl) > 0) sendToCloudflareQueue(true);
  }

  checkReminder();
}

// ─────────────────────────────────────────────
// Access Point setup mode
// ─────────────────────────────────────────────

#define AP_SSID "PresenceSetup"

void drawApSplash(const char* apSsid, const char* apPass, const char* apIp) {
  tft.fillScreen(TFT_BLACK);

  // Title bar
  tft.fillRect(0, 0, SCREEN_W, 30, 0x0014);
  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, 0x0014);
  const char* title = "WiFi Setup Mode";
  tft.setCursor((SCREEN_W - tft.textWidth(title)) / 2, 8);
  tft.print(title);

  // Instructions
  tft.setTextSize(1);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  const char* instr = "Connect to this network, then open:";
  tft.setCursor((SCREEN_W - tft.textWidth(instr)) / 2, 42);
  tft.print(instr);

  // SSID row
  tft.fillRoundRect(6, 58, SCREEN_W - 12, 34, 5, 0x1082);
  tft.setTextSize(1);
  tft.setTextColor(TFT_DARKGREY, 0x1082);
  tft.setCursor(14, 63);
  tft.print("Network (SSID)");
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, 0x1082);
  tft.setCursor(14, 74);
  tft.print(apSsid);

  // Password row
  tft.fillRoundRect(6, 100, SCREEN_W - 12, 34, 5, 0x1082);
  tft.setTextSize(1);
  tft.setTextColor(TFT_DARKGREY, 0x1082);
  tft.setCursor(14, 105);
  tft.print("Password");
  tft.setTextSize(2);
  tft.setTextColor(TFT_YELLOW, 0x1082);
  tft.setCursor(14, 116);
  tft.print(apPass);

  // URL row
  tft.fillRoundRect(6, 142, SCREEN_W - 12, 34, 5, 0x1082);
  tft.setTextSize(1);
  tft.setTextColor(TFT_DARKGREY, 0x1082);
  tft.setCursor(14, 147);
  tft.print("Config URL");
  String url = String("http://") + apIp + "/";
  tft.setTextSize(2);
  tft.setTextColor(0x07FF, 0x1082);  // cyan
  tft.setCursor(14, 158);
  tft.print(url);

  // Footer hint
  tft.setTextSize(1);
  tft.setTextColor(0x4208, TFT_BLACK);
  const char* hint = "Device will restart after saving";
  tft.setCursor((SCREEN_W - tft.textWidth(hint)) / 2, SCREEN_H - 12);
  tft.print(hint);
}

void startAPMode() {
  Serial.printf("[AP] Starting AP: SSID=%s  Pass=%s\n", AP_SSID, cfgApPass);
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, cfgApPass);
  delay(200);

  String apIp = WiFi.softAPIP().toString();
  Serial.printf("[AP] IP: %s\n", apIp.c_str());

  // Web server still uses the same handlers; update deviceIP for any frame rendering
  deviceIP = apIp;
  webServer.on("/",     HTTP_GET,  handleConfigRoot);
  webServer.on("/save", HTTP_POST, handleConfigSave);
  webServer.begin();
  Serial.println("[AP] Web server started");

  drawApSplash(AP_SSID, cfgApPass, apIp.c_str());

  // Blink blue LED while in AP mode
  pinMode(LED_BLUE, OUTPUT);
  bool ledState = false;
  while (true) {
    webServer.handleClient();
    static unsigned long lastBlink = 0;
    if (millis() - lastBlink >= 800) {
      lastBlink = millis();
      ledState = !ledState;
      digitalWrite(LED_BLUE, ledState ? LOW : HIGH);
    }
  }
}

// ─────────────────────────────────────────────
// setup()
// ─────────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  Serial.printf("[Init] Kunz firmware %s\n", KUNZ_FW);

  pinMode(LED_RED,   OUTPUT); digitalWrite(LED_RED,   HIGH);
  pinMode(LED_GREEN, OUTPUT); digitalWrite(LED_GREEN, HIGH);
  pinMode(LED_BLUE,  OUTPUT); digitalWrite(LED_BLUE,  HIGH);

  // Load config early so cfgBtnPin is set before pinMode
  loadConfig();
  bot = nullptr;  // will be (re-)created after WiFi/NVS

  pinMode(cfgBtnPin, INPUT_PULLUP);

  tft.init();
  tft.setRotation(1);

  // Re-attach PWM after tft.init(), which calls digitalWrite(TFT_BL, HIGH) and detaches PWM
  ledcSetup(BL_PWM_CHANNEL, BL_PWM_FREQ, BL_PWM_RES);
  ledcAttachPin(TFT_BL_PIN, BL_PWM_CHANNEL);
  ledcWrite(BL_PWM_CHANNEL, cfgBlFull);
  Serial.printf("[DIM] Backlight init: full brightness. Dim timeout: %lu ms\n", cfgBlDimMs);
  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSPI);
  ts.setRotation(1);

  // If no WiFi SSID has ever been configured, go straight to AP setup mode.
  if (strlen(cfgWifiSsid) == 0) {
    Serial.println("[WiFi] No SSID configured — starting AP setup mode");
    startAPMode();  // never returns; device restarts after config save
  }

  drawSplash("Connecting to WiFi...");
  WiFi.begin(cfgWifiSsid, cfgWifiPass);
  int att = 0;
  while (WiFi.status() != WL_CONNECTED && att++ < 40) delay(500);

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Connection failed — starting AP setup mode");
    startAPMode();  // never returns; device restarts after config save
  }

  deviceIP = WiFi.localIP().toString();
  Serial.printf("[WiFi] %s\n", deviceIP.c_str());

  // Show IP on splash so the user knows where to find the config page
  {
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setTextSize(2);
    String ipLine = "IP: " + WiFi.localIP().toString();
    int tw = tft.textWidth(ipLine.c_str());
    tft.setCursor((SCREEN_W - tw) / 2, 95);
    tft.print(ipLine);
    tft.setTextSize(1);
    tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
    const char* hint = "Open in browser to configure";
    tw = tft.textWidth(hint);
    tft.setCursor((SCREEN_W - tw) / 2, 122);
    tft.print(hint);
    delay(2500);
  }

  // Load all config from NVS (or defaults)
  loadConfig();
  bot = new UniversalTelegramBot(cfgBotToken, secureClient);

  secureClient.setInsecure();

  // Start web config server
  setupWebServer();
  setupOTA();

  // NTP sync
  drawSplash("Syncing time (NTP)...");
  configTime(NTP_UTC_OFFSET, NTP_DST_OFFSET, NTP_SERVER);
  unsigned long t0 = millis();
  while (!isTimeValid() && millis() - t0 < 5000) delay(200);
  ntpSynced = isTimeValid();
  Serial.printf("[NTP] %s\n", ntpSynced ? "OK" : "failed");

  // Telegram state restore
  drawSplash("Fetching last state...");
  lastSentText = fetchLastBotMessage();
  Serial.printf("[Init] Last TG msg: \"%s\"\n", lastSentText.c_str());

  toggleState = (lastSentText == stateToMsg(true));

  // Restore elapsed time from NVS wall-clock timestamp
  prefs.begin("tgstate", /*readOnly=*/true);
  uint32_t savedToggleTime = prefs.getUInt("toggleTime", 0);
  prefs.end();
  if (ntpSynced && savedToggleTime > 0 && (uint32_t)time(nullptr) >= savedToggleTime) {
    uint32_t elapsedSec = (uint32_t)time(nullptr) - savedToggleTime;
    toggledAt = (millis() > elapsedSec * 1000UL) ? millis() - elapsedSec * 1000UL : 1;
    Serial.printf("[Init] Restored toggledAt from NVS: %u s ago\n", elapsedSec);
  } else {
    toggledAt = 0;  // unknown
    Serial.println("[Init] toggledAt unknown (no NVS entry or NTP not synced)");
  }

  String curMsg = stateToMsg(toggleState);
  if (lastSentText != curMsg) {
    Serial.println("[Init] Out of sync, updating Telegram...");
    sendTelegram(curMsg);
  }

  setLED(toggleState);
  drawFrame(toggleState);
  invalidateLiveCache();
  updateLiveZones();
  lastActivityAt = millis();
}

// ─────────────────────────────────────────────
// loop()
// ─────────────────────────────────────────────

uint32_t get_value()
{
  return cfgBlDimMs;
}

void loop() {
  ArduinoOTA.handle();
  // Handle incoming HTTP config requests
  webServer.handleClient();

  if (otaInProgress) return;

  // 1-second clock/elapsed tick (not while a full-screen view is up)
  static unsigned long lastTick = 0;
  if (millis() - lastTick >= 1000) {
    lastTick = millis();
    if (uiMode == UI_MAIN || uiMode == UI_PICKER || uiMode == UI_CUSTOM) updateLiveZones();
  }

  // Printers, touch, "open until" picker, closing message, still-open reminder
  kunzExtrasTick();

  // Periodic Cloudflare Queue publish
  static unsigned long lastCfSend = 0;
  unsigned long cfIntervalMs = (unsigned long)cfgCfQueueSec * 1000UL;
  if (strlen(cfgCfQueueUrl) > 0 && millis() - lastCfSend >= cfIntervalMs) {
    lastCfSend = millis();
    sendToCloudflareQueue(toggleState);
  }

  // Backlight dimming after inactivity (touch wake is handled in kunzExtrasTick)
  if (!dimmed && millis() - lastActivityAt >= get_value()) {
    Serial.printf("[DIM] Dimming backlight after %lu ms of inactivity\n", millis() - lastActivityAt);
    ledcWrite(BL_PWM_CHANNEL, cfgBlDim);
    dimmed = true;
  }


  // Physical latching switch on cfgBtnPin: LOW = OPEN, HIGH = CLOSED
  static bool lastPinVal = HIGH;
  static unsigned long lastChange = 0;

  bool pinVal = digitalRead(cfgBtnPin);

  // Debounce: only act after the pin has been stable for 50 ms
  if (pinVal != lastPinVal) {
    lastChange  = millis();
    lastPinVal  = pinVal;
  }
  if (millis() - lastChange < 50) return;

  bool newState = (pinVal == LOW);   // LOW → OPEN, HIGH → CLOSED
  if (newState == toggleState) return;   // no change, nothing to do

  // Wake screen if dimmed; the switch position change wakes it
  if (dimmed) {
    Serial.println("[DIM] Waking backlight (button activity)");
    ledcWrite(BL_PWM_CHANNEL, cfgBlFull);
    dimmed = false;
    lastActivityAt = millis();
  }
  lastActivityAt = millis();

  Serial.printf("[BTN] pin=%s → state=%s\n", pinVal == LOW ? "LOW" : "HIGH",
                newState ? "OPEN" : "CLOSED");

  toggleState = newState;
  toggledAt   = millis();

  setLED(toggleState);
  drawFrame(toggleState);
  invalidateLiveCache();
  updateLiveZones();

  String newMsg = stateToMsg(toggleState);
  if (newMsg != lastSentText) {
    showNotification("Sending to Telegram...", TFT_NAVY);
    bool ok = sendTelegram(newMsg);
    delay(600);
    showNotification(ok ? "Sent!" : "Send failed!", ok ? 0x0340 : TFT_MAROON);
    delay(900);
    drawFrame(toggleState);
    invalidateLiveCache();
    updateLiveZones();
  }

  // Publish new state to Cloudflare Queue immediately on toggle
  if (strlen(cfgCfQueueUrl) > 0) {
    sendToCloudflareQueue(toggleState);
    lastCfSend = millis();  // reset periodic timer so we don't double-send
  }

  // OPEN → "open until?" picker; CLOSED → last-one-out message with live printer check
  onToggled(toggleState);
}

/*
 * ─────────────────────────────────────────────────────────────────────
 * TFT_eSPI  User_Setup.h  for ESP32-2432S028R (CYD)
 * ─────────────────────────────────────────────────────────────────────
 * Replace ALL content in  <Arduino libraries>/TFT_eSPI/User_Setup.h
 *
 * #define ILI9341_DRIVER
 * #define TFT_BL             21
 * #define TFT_BACKLIGHT_ON   HIGH
 * #define TFT_MISO           12
 * #define TFT_MOSI           13
 * #define TFT_SCLK           14
 * #define TFT_CS             15
 * #define TFT_DC              2
 * #define TFT_RST            -1
 * #define LOAD_GLCD
 * #define LOAD_FONT2
 * #define LOAD_FONT4
 * #define LOAD_FONT6
 * #define LOAD_FONT7
 * #define LOAD_FONT8
 * #define LOAD_GFXFF
 * #define SMOOTH_FONT
 * #define SPI_FREQUENCY       55000000
 * #define SPI_READ_FREQUENCY  20000000
 * #define SPI_TOUCH_FREQUENCY  2500000
 * ─────────────────────────────────────────────────────────────────────
 */
