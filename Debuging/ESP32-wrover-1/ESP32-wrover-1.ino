/*
 * ESP32-WROVER #1 : WiFi AP + captive portal = LIVE CAM + KONTROL ROBOT
 *
 *  - Memancarkan WiFi AP "Robot-Cam". Halaman portal berisi:
 *      live cam (MJPEG), status robot, tombol Kalibrasi / Mode Balancing, tombol Maju / Mundur (ditahan),
 *      slider KP KD KV KX + Advance settings, Simpan/Reset, slider 2 servo, dan Camera Settings.
 *  - Robot balancing berjalan di ESP32 #2. Semua perintah dari portal diteruskan ke #2 lewat UART,
 *    dan telemetri (state, pitch, pos) + parameter dikirim balik oleh #2.
 *
 * UART (silang): #1 TX = GPIO 32 -> #2 RX = GPIO 5 ; #1 RX = GPIO 33 <- #2 TX = GPIO 19 ; GND bersama.
 * Protokol (baris teks):
 *   ke #2   : E|status|teks  H|status|klien|stream|fps|heapKB|kamera  S|pan|tilt
 *             B|CAL  B|MODE|n  B|DRV|d  B|SET|key|val  B|SAVE  B|RESET  B|REQ
 *   dari #2 : T|state|pitch|pos_cm|cal|mode|imu   P|key=val,key=val,...
 * Kode status #1: 0 BOOTING, 1 WAITING CONNECTION, 2 CONNECTING, 3 BROADCASTING CAMERA, 4 CONNECTION LOST, 5 CAMERA ERROR
 *
 * Tidak butuh library tambahan. Aktifkan PSRAM di menu board.
 */

#include <WiFi.h>
#include <DNSServer.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include <Preferences.h>
#include <stdarg.h>

// ===================== PENGATURAN =====================
const char* AP_SSID = "Robot-Cam";
const char* AP_PASS = "";              // kosong = WiFi terbuka; minimal 8 karakter jika diisi
const int   AP_CHANNEL = 1;
const int   AP_MAX_CLIENTS = 4;
const IPAddress AP_IP(192, 168, 4, 1);

const int UART_TX = 32;
const int UART_RX = 33;

// Kamera terpasang terbalik -> putar 180 derajat lewat software
const bool CAM_VFLIP  = true;
const bool CAM_HFLIP  = true;
const uint32_t LOST_HOLD_MS = 5000;    // status CONNECTION LOST ditahan sekian ms

// Pin kamera: 1 = AI-Thinker ESP32-CAM, 2 = ESP-WROVER-KIT / Freenove WROVER CAM, 3 = CUSTOM (isi sendiri)
#define CAM_PRESET 2

#if CAM_PRESET == 1
  #define CAM_PWDN 32
  #define CAM_RESET -1
  #define CAM_XCLK 0
  #define CAM_SIOD 26
  #define CAM_SIOC 27
  #define CAM_D7 35
  #define CAM_D6 34
  #define CAM_D5 39
  #define CAM_D4 36
  #define CAM_D3 21
  #define CAM_D2 19
  #define CAM_D1 18
  #define CAM_D0 5
  #define CAM_VSYNC 25
  #define CAM_HREF 23
  #define CAM_PCLK 22
#elif CAM_PRESET == 2
  #define CAM_PWDN -1
  #define CAM_RESET -1
  #define CAM_XCLK 21
  #define CAM_SIOD 26
  #define CAM_SIOC 27
  #define CAM_D7 35
  #define CAM_D6 34
  #define CAM_D5 39
  #define CAM_D4 36
  #define CAM_D3 19
  #define CAM_D2 18
  #define CAM_D1 5
  #define CAM_D0 4
  #define CAM_VSYNC 25
  #define CAM_HREF 23
  #define CAM_PCLK 22
#else
  #define CAM_PWDN -1
  #define CAM_RESET -1
  #define CAM_XCLK -1
  #define CAM_SIOD -1
  #define CAM_SIOC -1
  #define CAM_D7 -1
  #define CAM_D6 -1
  #define CAM_D5 -1
  #define CAM_D4 -1
  #define CAM_D3 -1
  #define CAM_D2 -1
  #define CAM_D1 -1
  #define CAM_D0 -1
  #define CAM_VSYNC -1
  #define CAM_HREF -1
  #define CAM_PCLK -1
#endif

// ===================== STATUS, EVENT, UART =====================
enum Status : int { ST_BOOTING = 0, ST_WAITING = 1, ST_CONNECTING = 2, ST_BROADCASTING = 3, ST_LOST = 4, ST_CAM_ERROR = 5 };
enum EvType : uint8_t { EV_JOIN = 1, EV_LEAVE, EV_STREAM_START, EV_STREAM_STOP, EV_PAGE };
struct Ev { uint8_t type; uint8_t mac[6]; uint32_t arg; };

QueueHandle_t evq;
SemaphoreHandle_t linkMux;
DNSServer dnsServer;
HardwareSerial &Link = Serial2;

volatile bool cameraOk = false;
volatile int  streams = 0;
volatile uint32_t frameCount = 0;
uint32_t lostUntil = 0, lastHeartbeat = 0, lastFpsMs = 0, lastFrames = 0, lastCamTry = 0;
uint32_t fps = 0;
int lastSentStatus = -1;

// Data dari #2 (robot)
volatile int   balState = 0;
volatile float balPitch = 0, balPos = 0;
volatile int   balCal = 0, balMode = 0, balImu = 0;
volatile int   balDist = -1, balObs = 0;       // jarak depan (mm) & status penghindar rintangan dari #2
volatile uint32_t lastTelemMs = 0;
char paramsLine[480] = "";
portMUX_TYPE paramMux = portMUX_INITIALIZER_UNLOCKED;

char rxBuf[520];
int  rxIdx = 0;

// Servo (dikirim ke #2)
volatile int servoPan = 90, servoTilt = 90;
volatile bool servoDirty = false;

httpd_handle_t webHttpd = NULL, streamHttpd = NULL;

// Satu baris penuh ditulis sekaligus di dalam mutex (aman dari banyak task)
void linkSend(const char *fmt, ...) {
  char b[200];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(b, sizeof(b) - 1, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  if (n > (int)sizeof(b) - 2) n = sizeof(b) - 2;
  b[n++] = '\n';
  xSemaphoreTake(linkMux, portMAX_DELAY);
  Link.write((const uint8_t *)b, n);
  xSemaphoreGive(linkMux);
}

void pushEv(uint8_t type, const uint8_t *mac = NULL, uint32_t arg = 0) {
  Ev e = {};
  e.type = type;
  if (mac) memcpy(e.mac, mac, 6);
  e.arg = arg;
  xQueueSend(evq, &e, 0);
}

int computeStatus() {
  if (!cameraOk) return ST_CAM_ERROR;
  if (streams > 0) return ST_BROADCASTING;
  if (WiFi.softAPgetStationNum() > 0) return ST_CONNECTING;
  if ((int32_t)(lostUntil - millis()) > 0) return ST_LOST;
  return ST_WAITING;
}

void sendEvent(const char *fmt, ...) {
  char text[64];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(text, sizeof(text), fmt, ap);
  va_end(ap);
  int st = computeStatus();
  lastSentStatus = st;
  linkSend("E|%d|%s", st, text);
  Serial.printf("[EVENT] (%d) %s\n", st, text);
}

bool robotLinkOk() {
  uint32_t t = lastTelemMs;
  return t != 0 && (millis() - t) < 2000;
}

// ===================== PENGATURAN KAMERA (bisa diubah dari portal) =====================
struct FsOpt { framesize_t fs; const char *label; };
const FsOpt FS_OPTS[] = {
  {FRAMESIZE_QQVGA, "160x120"},  {FRAMESIZE_QVGA, "320x240"},  {FRAMESIZE_CIF, "400x296"},
  {FRAMESIZE_VGA,   "640x480"},  {FRAMESIZE_SVGA, "800x600"},  {FRAMESIZE_XGA, "1024x768"},
  {FRAMESIZE_SXGA,  "1280x1024"}, {FRAMESIZE_UXGA, "1600x1200"},
};
const int FS_COUNT = sizeof(FS_OPTS) / sizeof(FS_OPTS[0]);

int camXclkMHz  = 30;      // c.xclk_freq_hz = camXclkMHz * 1000000
int camQuality  = 20;      // c.jpeg_quality (4..63, makin kecil = makin bagus)
int camFrameIdx = 3;       // indeks FS_OPTS (3 = VGA)
volatile bool camPending = false;
volatile uint32_t camLastChange = 0;
bool camSavePending = false;
Preferences prefs;

int maxFrameIdx() { return psramFound() ? FS_COUNT - 1 : 4; }

void loadCamSettings() {
  prefs.begin("camset", true);
  camXclkMHz  = prefs.getInt("xclk", 30);
  camQuality  = prefs.getInt("q", 20);
  camFrameIdx = prefs.getInt("fs", psramFound() ? 3 : 1);
  prefs.end();
  camXclkMHz  = constrain(camXclkMHz, 10, 40);
  camQuality  = constrain(camQuality, 4, 63);
  camFrameIdx = constrain(camFrameIdx, 0, maxFrameIdx());
}

void saveCamSettings() {
  prefs.begin("camset", false);
  prefs.putInt("xclk", camXclkMHz);
  prefs.putInt("q", camQuality);
  prefs.putInt("fs", camFrameIdx);
  prefs.end();
}

void markCamChanged() {
  camLastChange = millis();
  camPending = true;
}

void setCamXclk(int mhz) {
  camXclkMHz = constrain(mhz, 10, 40);
  sensor_t *s = cameraOk ? esp_camera_sensor_get() : NULL;
  if (s && s->set_xclk) s->set_xclk(s, LEDC_TIMER_0, camXclkMHz);
  markCamChanged();
}

void setCamQuality(int q) {
  camQuality = constrain(q, 4, 63);
  sensor_t *s = cameraOk ? esp_camera_sensor_get() : NULL;
  if (s) s->set_quality(s, camQuality);
  markCamChanged();
}

void setCamFrame(int idx) {
  camFrameIdx = constrain(idx, 0, maxFrameIdx());
  sensor_t *s = cameraOk ? esp_camera_sensor_get() : NULL;
  if (s) s->set_framesize(s, FS_OPTS[camFrameIdx].fs);
  markCamChanged();
}

// ===================== HALAMAN WEB =====================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="id"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot Cam</title>
<style>
*{box-sizing:border-box}
body{font-family:system-ui,sans-serif;background:#0b0f19;color:#e5e7eb;margin:0 auto;padding:10px;max-width:560px}
h1{font-size:18px;margin:0 0 8px}
#cam{background:#000;border-radius:10px;overflow:hidden;margin-bottom:10px}
#vid{display:block;width:100%;max-height:48vh;object-fit:contain;background:#111}
#cs{padding:4px 8px;font-size:12px;color:#9ca3af}
.card{background:#1f2937;border-radius:12px;padding:12px;margin-bottom:12px}
.row{display:flex;gap:10px;margin-bottom:12px}
button{flex:1;padding:14px 8px;border:0;border-radius:10px;background:#374151;color:#fff;font-size:16px}
button:active{filter:brightness(1.3)}
.wide{width:100%;flex:none;margin-bottom:12px;background:#4b5563}
#btnMode.on{background:#16a34a}
#btnCal{background:#2563eb}
#btnSave{background:#7c3aed}
.hidden{display:none}
.st{font-size:18px;font-weight:700}
.pitch{font-size:34px;font-weight:800;margin-top:4px}
.p{margin-bottom:14px}
.l{display:flex;justify-content:space-between;margin-bottom:6px;font-size:14px}
.l b{color:#fff}
.s{display:flex;gap:8px;align-items:center}
.s button{flex:0 0 46px;padding:8px 0;font-size:20px}
.s input{flex:1;width:100%;height:34px}
small{color:#9ca3af}
#msg{min-height:20px;margin:-4px 0 10px;color:#fbbf24;font-size:14px}
.drv{padding:26px 8px;font-size:20px;background:#0f766e;touch-action:none;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
.drv:active{background:#14b8a6}
#sc{width:100%;flex:none;margin-top:6px;padding:8px;font-size:14px}
</style></head><body>
<h1>Robot Balancing + Live Cam</h1>
<div id="cam"><img id="vid" alt=""><div id="cs">Menghubungkan ke kamera...</div></div>

<div class="card">
  <div class="st" id="state">...</div>
  <div class="pitch"><span id="pitch">0.0</span>&deg;</div>
  <small id="calinfo"></small><br><small id="posinfo"></small><br><small id="obsinfo"></small>
</div>
<div class="row">
  <button id="btnCal">Kalibrasi</button>
  <button id="btnMode">Mode Balancing: OFF</button>
</div>
<div id="msg"></div>
<div class="row">
  <button class="drv" id="btnFwd">&#9650; Maju</button>
  <button class="drv" id="btnBack">&#9660; Mundur</button>
</div>
<div class="card" id="main"></div>
<button id="btnAdv" class="wide">Advance settings &#9662;</button>
<div class="card hidden" id="adv"></div>
<div class="row">
  <button id="btnSave">Simpan ke memori</button>
  <button id="btnReset">Reset default</button>
</div>

<div class="card" id="sv">
  <div class="l"><span>Servo 1 - Pan (kiri/kanan)</span><b id="lbp">90&deg;</b></div>
  <input type="range" id="svp" min="0" max="180" step="1" value="90" style="width:100%">
  <div class="l" style="margin-top:10px"><span>Servo 2 - Tilt (atas/bawah)</span><b id="lbt">90&deg;</b></div>
  <input type="range" id="svt" min="0" max="180" step="1" value="90" style="width:100%">
  <button id="sc">Center</button>
</div>

<button id="cb" class="wide">Camera Settings &#9662;</button>
<div class="card hidden" id="cp">
  <div class="l"><span>Frekuensi kamera (XCLK)</span><b id="lx"></b></div>
  <input type="range" id="rx" min="10" max="40" step="1" value="30" style="width:100%">
  <div class="l" style="margin-top:10px"><span>Kualitas JPEG (kecil = bagus)</span><b id="lq"></b></div>
  <input type="range" id="rq" min="4" max="63" step="1" value="20" style="width:100%">
  <div class="l" style="margin-top:10px"><span>Ukuran frame</span><b id="lf"></b></div>
  <input type="range" id="rf" min="0" max="7" step="1" value="3" style="width:100%">
</div>

<script>
const $=id=>document.getElementById(id);
const RN=['IDLE (mode off)','KALIBRASI','MENUNGGU BERDIRI','BALANCING','JATUH'];

// ---- Live cam ----
const vid=$('vid'), cs=$('cs');
function startCam(){ vid.src='http://'+location.hostname+':81/stream?'+Date.now(); }
vid.onload=function(){ cs.textContent='LIVE'; };
vid.onerror=function(){ cs.textContent='Kamera terputus, mencoba lagi...'; setTimeout(startCam,1000); };
startCam();

// ---- Slider parameter robot ----
const MAIN=[
 {k:'kp',n:'KP',min:0,max:6000,step:10,d:0},
 {k:'kd',n:'KD',min:0,max:400,step:1,d:0},
 {k:'kv',n:'KV',min:0,max:0.002,step:0.00001,d:5},
 {k:'kx',n:'KX (penahan posisi)',min:0,max:0.001,step:0.00001,d:5}];
const ADV=[
 {k:'loop',n:'Periode loop (\u00B5s)',min:2000,max:10000,step:500,d:0},
 {k:'alpha',n:'Filter komplementer (\u03B1)',min:0.9,max:0.999,step:0.001,d:3},
 {k:'ratelpf',n:'Filter gyro suku D (0 = mati)',min:0,max:0.9,step:0.05,d:2},
 {k:'offset',n:'Offset sudut seimbang (\u00B0)',min:-5,max:5,step:0.1,d:1},
 {k:'maxtgt',n:'Batas sudut target KV (\u00B0)',min:0,max:10,step:0.5,d:1},
 {k:'maxspd',n:'Kecepatan maks (step/s)',min:1000,max:15000,step:500,d:0},
 {k:'startwin',n:'Batas pitch mulai \u00B1 (\u00B0)',min:1,max:15,step:0.5,d:1},
 {k:'fall',n:'Batas sudut jatuh (\u00B0)',min:15,max:60,step:1,d:0},
 {k:'walklean',n:'Sudut condong jalan (\u00B0)',min:0,max:5,step:0.1,d:1},
 {k:'walkspd',n:'Batas kecepatan jalan (step/s)',min:0,max:8000,step:100,d:0},
 {k:'obsen',n:'Hindari rintangan (0 = mati, 1 = aktif)',min:0,max:1,step:1,d:0},
 {k:'obsdist',n:'Jarak aman rintangan (mm)',min:200,max:1500,step:10,d:0},
 {k:'obstol',n:'Toleransi jarak (mm)',min:20,max:300,step:10,d:0},
 {k:'retspd',n:'Kecepatan mundur otomatis (step/s)',min:300,max:5000,step:100,d:0}];
const timers={};
let modeNow=false;
function sendParam(k,v){clearTimeout(timers[k]);timers[k]=setTimeout(()=>fetch('/set?k='+k+'&v='+v).catch(()=>{}),80);}
function build(list,el){
  list.forEach(c=>{
    const d=document.createElement('div');d.className='p';
    d.innerHTML='<div class="l"><span>'+c.n+'</span><b id="v_'+c.k+'"></b></div>'+
      '<div class="s"><button>\u2212</button><input type="range" id="r_'+c.k+'" min="'+c.min+'" max="'+c.max+'" step="'+c.step+'"><button>+</button></div>';
    el.appendChild(d);
    const r=d.querySelector('input'),b=d.querySelectorAll('button');
    const upd=()=>{$('v_'+c.k).textContent=parseFloat(r.value).toFixed(c.d);};
    const apply=()=>{upd();sendParam(c.k,r.value);};
    r.addEventListener('input',apply);
    b[0].onclick=()=>{r.value=Math.max(c.min,parseFloat(r.value)-c.step);apply();};
    b[1].onclick=()=>{r.value=Math.min(c.max,parseFloat(r.value)+c.step);apply();};
    c.upd=upd;c.r=r;
  });
}
build(MAIN,$('main'));build(ADV,$('adv'));
let loadTries=0;
async function loadParams(){
  try{
    const p=await (await fetch('/params')).json();
    let got=0;
    MAIN.concat(ADV).forEach(c=>{if(p[c.k]!==undefined){c.r.value=p[c.k];c.upd();got++;}});
    if(!got && loadTries++<15) setTimeout(loadParams,1000);
  }catch(e){ if(loadTries++<15) setTimeout(loadParams,1000); }
}
$('btnAdv').onclick=()=>{$('adv').classList.toggle('hidden');};

let mt;
function msg(t){const m=$('msg');m.textContent=t;clearTimeout(mt);mt=setTimeout(()=>{m.textContent='';},3000);}
$('btnCal').onclick=async()=>{
  try{const r=await (await fetch('/cal')).json();
    msg(r.ok?'Kalibrasi dimulai, jangan sentuh robot 3 detik':r.msg);}catch(e){}
};
$('btnMode').onclick=async()=>{
  try{const r=await (await fetch('/mode?on='+(modeNow?0:1))).json();
    if(!r.ok)msg(r.msg);}catch(e){}
};
$('btnSave').onclick=async()=>{try{await fetch('/save');msg('Tersimpan \u2713');}catch(e){}};
$('btnReset').onclick=async()=>{
  try{await fetch('/reset');msg('Dikembalikan ke default');loadTries=0;setTimeout(loadParams,500);}catch(e){}
};

// ---- Maju / mundur: hanya bergerak selama ditahan ----
let dTimer=null,dDir=0;
function driveSend(d){fetch('/drive?d='+d,{keepalive:true}).catch(()=>{});}
function driveStart(d){dDir=d;driveSend(d);clearInterval(dTimer);dTimer=setInterval(()=>driveSend(dDir),150);}
function driveStop(){if(!dTimer)return;clearInterval(dTimer);dTimer=null;dDir=0;driveSend(0);}
function bindDrive(id,d){
  const b=$(id);
  b.addEventListener('pointerdown',e=>{e.preventDefault();try{b.setPointerCapture(e.pointerId);}catch(_){}driveStart(d);});
  ['pointerup','pointercancel','lostpointercapture'].forEach(ev=>b.addEventListener(ev,driveStop));
  b.addEventListener('contextmenu',e=>e.preventDefault());
}
bindDrive('btnFwd',1);bindDrive('btnBack',-1);
window.addEventListener('blur',driveStop);
document.addEventListener('visibilitychange',driveStop);

// ---- Status robot ----
async function poll(){
  try{
    const s=await (await fetch('/status')).json();
    if(!s.link){
      $('state').textContent='Robot (#2) tidak terhubung';
      $('calinfo').textContent='';$('posinfo').textContent='';$('obsinfo').textContent='';
    }else{
      $('state').textContent=RN[s.rs]||'?';
      $('pitch').textContent=s.pitch.toFixed(1);
      $('calinfo').textContent=!s.imu?'MPU6050 tidak terdeteksi':(s.cal?'Sudah dikalibrasi':'Belum dikalibrasi - tekan Kalibrasi dulu');
      $('posinfo').textContent=(s.rs===3)?('Pergeseran dari titik diam: '+s.pos.toFixed(1)+' cm'):'';
      const OBS=['Rintangan: nonaktif / sensor tidak menghadap depan','Rintangan: jarak aman','Rintangan: STOP, terlalu dekat','Rintangan: MUNDUR otomatis'];
      $('obsinfo').textContent='Jarak depan: '+(s.dist>=0?(s.dist/10).toFixed(0)+' cm':'-')+' | '+(OBS[s.obs]||'');
    }
    modeNow=!!s.mode;
    $('btnMode').textContent='Mode Balancing: '+(modeNow?'ON':'OFF');
    $('btnMode').classList.toggle('on',modeNow);
  }catch(e){$('state').textContent='Terputus dari #1...';}
  setTimeout(poll,300);
}

// ---- Servo ----
const svp=$('svp'), svt=$('svt'), lbp=$('lbp'), lbt=$('lbt');
let svTimer=null;
function svLab(){ lbp.innerHTML=svp.value+'&deg;'; lbt.innerHTML=svt.value+'&deg;'; }
function svSend(){ clearTimeout(svTimer); svTimer=setTimeout(function(){ fetch('/servo?p='+svp.value+'&t='+svt.value).catch(function(){}); },40); }
svp.oninput=function(){ svLab(); svSend(); };
svt.oninput=function(){ svLab(); svSend(); };
$('sc').onclick=function(){ svp.value=90; svt.value=90; svLab(); svSend(); };
fetch('/servo').then(function(r){return r.json();}).then(function(j){ svp.value=j.p; svt.value=j.t; svLab(); }).catch(function(){});

// ---- Camera Settings ----
const FS=['160x120','320x240','400x296','640x480','800x600','1024x768','1280x1024','1600x1200'];
const cb=$('cb'), cp=$('cp'), rx=$('rx'), rq=$('rq'), rf=$('rf'), lx=$('lx'), lq=$('lq'), lf=$('lf');
const tm={};
function lab(){ lx.textContent=rx.value+' MHz'; lq.textContent=rq.value; lf.textContent=FS[rf.value]; }
function snd(k,val){ clearTimeout(tm[k]); tm[k]=setTimeout(function(){ fetch('/cam?'+k+'='+val).catch(function(){}); },150); }
rx.oninput=function(){ lab(); snd('xclk',rx.value); };
rq.oninput=function(){ lab(); snd('q',rq.value); };
rf.oninput=function(){ lab(); snd('fs',rf.value); };
cb.onclick=function(){
  cp.classList.toggle('hidden');
  cb.innerHTML='Camera Settings '+(cp.classList.contains('hidden')?'&#9662;':'&#9652;');
};
fetch('/cam').then(function(r){return r.json();}).then(function(j){
  rx.value=j.xclk; rq.value=j.q; rf.max=j.max; rf.value=j.fs; lab();
}).catch(function(){});

loadParams();poll();
</script></body></html>
)rawliteral";

// ===================== HTTP HANDLER =====================
static const char *STREAM_CT = "multipart/x-mixed-replace;boundary=123456789000000000000987654321";
static const char *STREAM_BOUNDARY = "\r\n--123456789000000000000987654321\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t sendJson(httpd_req_t *req, const char *s) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, s, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t index_handler(httpd_req_t *req) {
  static uint32_t lastPush = 0;
  if (millis() - lastPush > 3000) { lastPush = millis(); pushEv(EV_PAGE); }
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

// Status gabungan: robot (#2) + kamera/WiFi (#1)
static esp_err_t status_handler(httpd_req_t *req) {
  char b[260];
  snprintf(b, sizeof(b), "{\"rs\":%d,\"pitch\":%.2f,\"pos\":%.1f,\"cal\":%d,\"mode\":%d,\"imu\":%d,\"dist\":%d,\"obs\":%d,\"link\":%d,\"clients\":%d,\"fps\":%u}",
           (int)balState, (float)balPitch, (float)balPos, (int)balCal, (int)balMode, (int)balImu, (int)balDist, (int)balObs,
           robotLinkOk() ? 1 : 0, WiFi.softAPgetStationNum(), (unsigned)fps);
  return sendJson(req, b);
}

// Parameter robot (cache dari #2) -> JSON. Meminta data terbaru juga ke #2.
static esp_err_t params_handler(httpd_req_t *req) {
  linkSend("B|REQ");
  char local[480];
  portENTER_CRITICAL(&paramMux);
  strncpy(local, paramsLine, sizeof(local));
  local[sizeof(local) - 1] = 0;
  portEXIT_CRITICAL(&paramMux);

  char json[640];
  int n = snprintf(json, sizeof(json), "{");
  bool first = true;
  char *save = NULL;
  for (char *tok = strtok_r(local, ",", &save); tok && n < (int)sizeof(json) - 40; tok = strtok_r(NULL, ",", &save)) {
    char *eq = strchr(tok, '=');
    if (!eq) continue;
    *eq = 0;
    n += snprintf(json + n, sizeof(json) - n, "%s\"%s\":%s", first ? "" : ",", tok, eq + 1);
    first = false;
  }
  snprintf(json + n, sizeof(json) - n, "}");
  return sendJson(req, json);
}

static esp_err_t set_handler(httpd_req_t *req) {
  char qs[96], k[20], v[20];
  if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK &&
      httpd_query_key_value(qs, "k", k, sizeof(k)) == ESP_OK &&
      httpd_query_key_value(qs, "v", v, sizeof(v)) == ESP_OK) {
    for (char *c = k; *c; c++) if (!((*c >= 'a' && *c <= 'z') || (*c >= '0' && *c <= '9'))) return sendJson(req, "{\"ok\":0}");
    for (char *c = v; *c; c++) if (!((*c >= '0' && *c <= '9') || *c == '.' || *c == '-')) return sendJson(req, "{\"ok\":0}");
    linkSend("B|SET|%s|%s", k, v);
    return sendJson(req, "{\"ok\":1}");
  }
  return sendJson(req, "{\"ok\":0}");
}

static esp_err_t cal_handler(httpd_req_t *req) {
  if (!robotLinkOk()) return sendJson(req, "{\"ok\":0,\"msg\":\"Robot (#2) tidak terhubung.\"}");
  if (!balImu)        return sendJson(req, "{\"ok\":0,\"msg\":\"MPU6050 tidak terdeteksi.\"}");
  linkSend("B|CAL");
  return sendJson(req, "{\"ok\":1}");
}

static esp_err_t mode_handler(httpd_req_t *req) {
  char qs[32], v[8] = "0";
  if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) httpd_query_key_value(qs, "on", v, sizeof(v));
  bool on = (v[0] == '1');
  if (on) {
    if (!robotLinkOk()) return sendJson(req, "{\"ok\":0,\"msg\":\"Robot (#2) tidak terhubung.\"}");
    if (!balImu)        return sendJson(req, "{\"ok\":0,\"msg\":\"MPU6050 tidak terdeteksi.\"}");
    if (balState == 1)  return sendJson(req, "{\"ok\":0,\"msg\":\"Tunggu kalibrasi selesai.\"}");
    if (!balCal)        return sendJson(req, "{\"ok\":0,\"msg\":\"Kalibrasi dulu sebelum mengaktifkan mode balancing.\"}");
  }
  linkSend("B|MODE|%d", on ? 1 : 0);
  return sendJson(req, "{\"ok\":1}");
}

static esp_err_t drive_handler(httpd_req_t *req) {
  char qs[32], v[8] = "0";
  if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) httpd_query_key_value(qs, "d", v, sizeof(v));
  int d = atoi(v);
  linkSend("B|DRV|%d", d > 0 ? 1 : (d < 0 ? -1 : 0));
  return sendJson(req, "{\"ok\":1}");
}

static esp_err_t save_handler(httpd_req_t *req) {
  linkSend("B|SAVE");
  return sendJson(req, "{\"ok\":1}");
}

static esp_err_t reset_handler(httpd_req_t *req) {
  portENTER_CRITICAL(&paramMux);
  paramsLine[0] = 0;               // buang cache lama; #2 akan mengirim nilai default
  portEXIT_CRITICAL(&paramMux);
  linkSend("B|RESET");
  return sendJson(req, "{\"ok\":1}");
}

// /servo : membaca posisi ; /servo?p=90&t=90 : atur pan (p) dan/atau tilt (t), 0..180
static esp_err_t servo_handler(httpd_req_t *req) {
  char qs[64], val[12];
  if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) {
    bool changed = false;
    if (httpd_query_key_value(qs, "p", val, sizeof(val)) == ESP_OK) { servoPan = constrain(atoi(val), 0, 180); changed = true; }
    if (httpd_query_key_value(qs, "t", val, sizeof(val)) == ESP_OK) { servoTilt = constrain(atoi(val), 0, 180); changed = true; }
    if (changed) servoDirty = true;
  }
  char b[48];
  snprintf(b, sizeof(b), "{\"p\":%d,\"t\":%d}", (int)servoPan, (int)servoTilt);
  return sendJson(req, b);
}

// /cam : membaca pengaturan kamera ; /cam?xclk=30 | q=20 | fs=3 : mengubah
static esp_err_t cam_handler(httpd_req_t *req) {
  char qs[96], val[16];
  if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) {
    if (httpd_query_key_value(qs, "xclk", val, sizeof(val)) == ESP_OK) setCamXclk(atoi(val));
    if (httpd_query_key_value(qs, "q", val, sizeof(val)) == ESP_OK)    setCamQuality(atoi(val));
    if (httpd_query_key_value(qs, "fs", val, sizeof(val)) == ESP_OK)   setCamFrame(atoi(val));
  }
  char b[96];
  snprintf(b, sizeof(b), "{\"xclk\":%d,\"q\":%d,\"fs\":%d,\"max\":%d}", camXclkMHz, camQuality, camFrameIdx, maxFrameIdx());
  return sendJson(req, b);
}

// Semua alamat lain (pengecekan koneksi Android/iOS/Windows) -> halaman utama = captive portal
static esp_err_t redirect_handler(httpd_req_t *req) {
  httpd_resp_set_status(req, "302 Found");
  httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t stream_handler(httpd_req_t *req) {
  if (!cameraOk) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "camera error");
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, STREAM_CT);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  __atomic_fetch_add(&streams, 1, __ATOMIC_SEQ_CST);
  pushEv(EV_STREAM_START);

  uint32_t frames = 0;
  esp_err_t res = ESP_OK;
  char part[64];
  while (res == ESP_OK) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { res = ESP_FAIL; break; }
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) {
      size_t hl = snprintf(part, sizeof(part), STREAM_PART, (unsigned)fb->len);
      res = httpd_resp_send_chunk(req, part, hl);
    }
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res == ESP_OK) { frames++; frameCount++; }
  }
  __atomic_fetch_sub(&streams, 1, __ATOMIC_SEQ_CST);
  pushEv(EV_STREAM_STOP, NULL, frames);
  return res;
}

void registerUri(httpd_handle_t h, const char *uri, esp_err_t (*fn)(httpd_req_t *)) {
  httpd_uri_t u = {};
  u.uri = uri;
  u.method = HTTP_GET;
  u.handler = fn;
  httpd_register_uri_handler(h, &u);
}

void startHttp() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.uri_match_fn = httpd_uri_match_wildcard;
  cfg.max_uri_handlers = 16;
  cfg.lru_purge_enable = true;
  cfg.stack_size = 6144;
  if (httpd_start(&webHttpd, &cfg) == ESP_OK) {
    registerUri(webHttpd, "/", index_handler);
    registerUri(webHttpd, "/status", status_handler);
    registerUri(webHttpd, "/params", params_handler);
    registerUri(webHttpd, "/set", set_handler);
    registerUri(webHttpd, "/cal", cal_handler);
    registerUri(webHttpd, "/mode", mode_handler);
    registerUri(webHttpd, "/drive", drive_handler);
    registerUri(webHttpd, "/save", save_handler);
    registerUri(webHttpd, "/reset", reset_handler);
    registerUri(webHttpd, "/servo", servo_handler);
    registerUri(webHttpd, "/cam", cam_handler);
    registerUri(webHttpd, "/*", redirect_handler);     // harus terakhir
  }

  httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
  scfg.server_port = 81;
  scfg.ctrl_port += 1;
  scfg.lru_purge_enable = true;
  if (httpd_start(&streamHttpd, &scfg) == ESP_OK) registerUri(streamHttpd, "/stream", stream_handler);
}

// ===================== KAMERA =====================
bool initCamera() {
  if (CAM_XCLK < 0 || CAM_SIOD < 0 || CAM_SIOC < 0 || CAM_VSYNC < 0 || CAM_HREF < 0 || CAM_PCLK < 0 ||
      CAM_D0 < 0 || CAM_D1 < 0 || CAM_D2 < 0 || CAM_D3 < 0 || CAM_D4 < 0 || CAM_D5 < 0 || CAM_D6 < 0 || CAM_D7 < 0) {
    sendEvent("camera pins not set");
    return false;
  }
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = CAM_D0; c.pin_d1 = CAM_D1; c.pin_d2 = CAM_D2; c.pin_d3 = CAM_D3;
  c.pin_d4 = CAM_D4; c.pin_d5 = CAM_D5; c.pin_d6 = CAM_D6; c.pin_d7 = CAM_D7;
  c.pin_xclk = CAM_XCLK; c.pin_pclk = CAM_PCLK; c.pin_vsync = CAM_VSYNC; c.pin_href = CAM_HREF;
  c.pin_sccb_sda = CAM_SIOD; c.pin_sccb_scl = CAM_SIOC;
  c.pin_pwdn = CAM_PWDN; c.pin_reset = CAM_RESET;
  c.xclk_freq_hz = camXclkMHz * 1000000;
  c.pixel_format = PIXFORMAT_JPEG;
  // Buffer dialokasikan untuk ukuran terbesar yang boleh dipilih di slider; ukuran sebenarnya diatur setelah init.
  if (psramFound()) {
    c.frame_size = FRAMESIZE_UXGA;
    c.jpeg_quality = camQuality;
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    c.frame_size = FRAMESIZE_SVGA;
    c.jpeg_quality = camQuality;
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_camera_deinit();
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    sendEvent("camera FAIL 0x%X", (unsigned)err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_framesize(s, FS_OPTS[camFrameIdx].fs);
    s->set_quality(s, camQuality);
    s->set_vflip(s, CAM_VFLIP ? 1 : 0);
    s->set_hmirror(s, CAM_HFLIP ? 1 : 0);
  }
  sendEvent("camera OK PID 0x%02X %s", s ? s->id.PID : 0, FS_OPTS[camFrameIdx].label);
  return true;
}

// ===================== WIFI =====================
void onWiFiEvent(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_AP_STACONNECTED)         pushEv(EV_JOIN, info.wifi_ap_staconnected.mac);
  else if (event == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) pushEv(EV_LEAVE, info.wifi_ap_stadisconnected.mac);
}

void macStr(const uint8_t *m, char *out) {
  snprintf(out, 18, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
}

void handleEvents() {
  Ev e;
  char mac[18];
  while (xQueueReceive(evq, &e, 0) == pdTRUE) {
    switch (e.type) {
      case EV_JOIN:
        macStr(e.mac, mac);
        sendEvent("client joined %s", mac);
        break;
      case EV_LEAVE:
        macStr(e.mac, mac);
        lostUntil = millis() + LOST_HOLD_MS;
        sendEvent("client left %s", mac);
        break;
      case EV_PAGE:
        sendEvent("portal page opened");
        break;
      case EV_STREAM_START:
        sendEvent("camera stream started");
        break;
      case EV_STREAM_STOP:
        if (WiFi.softAPgetStationNum() == 0) lostUntil = millis() + LOST_HOLD_MS;
        sendEvent("stream stopped %u frames", (unsigned)e.arg);
        break;
    }
  }
}

// ===================== UART DARI #2 =====================
void handleRx(char *line) {
  if (line[0] == 'T' && line[1] == '|') {
    int st, cal, mode, imu, dist = -1, obs = 0;
    float pitch, pos;
    int n = sscanf(line, "T|%d|%f|%f|%d|%d|%d|%d|%d", &st, &pitch, &pos, &cal, &mode, &imu, &dist, &obs);
    if (n >= 6) {
      balState = st; balPitch = pitch; balPos = pos; balCal = cal; balMode = mode; balImu = imu;
      balDist = (n >= 8) ? dist : -1;
      balObs = (n >= 8) ? obs : 0;
      lastTelemMs = millis();
    }
  } else if (line[0] == 'P' && line[1] == '|') {
    portENTER_CRITICAL(&paramMux);
    strncpy(paramsLine, line + 2, sizeof(paramsLine) - 1);
    paramsLine[sizeof(paramsLine) - 1] = 0;
    portEXIT_CRITICAL(&paramMux);
  }
}

void rxPoll() {
  while (Link.available()) {
    char c = Link.read();
    if (c == '\n') {
      rxBuf[rxIdx] = 0;
      if (rxIdx > 0) handleRx(rxBuf);
      rxIdx = 0;
    } else if (c != '\r') {
      if (rxIdx < (int)sizeof(rxBuf) - 1) rxBuf[rxIdx++] = c;
      else rxIdx = 0;
    }
  }
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);
  linkMux = xSemaphoreCreateMutex();
  Link.setRxBufferSize(1024);
  Link.setTxBufferSize(512);
  Link.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  evq = xQueueCreate(16, sizeof(Ev));
  delay(500);
  sendEvent("board #1 boot");

  loadCamSettings();
  cameraOk = initCamera();
  lastCamTry = millis();

  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_IP, IPAddress(255, 255, 255, 0));
  bool ok = (strlen(AP_PASS) >= 8) ? WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, 0, AP_MAX_CLIENTS)
                                   : WiFi.softAP(AP_SSID, NULL, AP_CHANNEL, 0, AP_MAX_CLIENTS);
  WiFi.setSleep(false);
  dnsServer.start(53, "*", AP_IP);     // semua domain -> 192.168.4.1 (captive portal)
  startHttp();

  if (ok) sendEvent("AP up %s 192.168.4.1", AP_SSID);
  else    sendEvent("AP FAILED to start");
}

void loop() {
  dnsServer.processNextRequest();
  rxPoll();
  handleEvents();

  uint32_t now = millis();

  // Status berubah tanpa event (mis. CONNECTION LOST -> WAITING)
  int st = computeStatus();
  if (st != lastSentStatus) {
    const char *msg = (st == ST_WAITING) ? "waiting for connection" :
                      (st == ST_LOST) ? "connection lost" :
                      (st == ST_CONNECTING) ? "connecting" :
                      (st == ST_BROADCASTING) ? "broadcasting camera" :
                      (st == ST_CAM_ERROR) ? "camera error" : "status changed";
    sendEvent("%s", msg);
  }

  // Coba lagi kamera tiap 10 detik jika gagal
  if (!cameraOk && now - lastCamTry >= 10000) {
    lastCamTry = now;
    cameraOk = initCamera();
  }

  // Pengaturan kamera: laporkan ke #2 setelah slider berhenti, lalu simpan ke flash
  if (camPending && now - camLastChange > 600) {
    camPending = false;
    camSavePending = true;
    sendEvent("cam %dMHz Q%d %s", camXclkMHz, camQuality, FS_OPTS[camFrameIdx].label);
  }
  if (camSavePending && now - camLastChange > 3000) {
    camSavePending = false;
    saveCamSettings();
  }

  // Servo: kirim posisi baru ke #2 (diulang tiap detik oleh heartbeat)
  if (servoDirty) {
    servoDirty = false;
    linkSend("S|%d|%d", (int)servoPan, (int)servoTilt);
  }

  // Hitung FPS
  if (now - lastFpsMs >= 1000) {
    uint32_t f = frameCount;
    fps = (f - lastFrames) * 1000 / (now - lastFpsMs);
    lastFrames = f;
    lastFpsMs = now;
  }

  // Heartbeat ke #2
  if (now - lastHeartbeat >= 1000) {
    lastHeartbeat = now;
    linkSend("S|%d|%d", (int)servoPan, (int)servoTilt);
    linkSend("H|%d|%d|%d|%u|%u|%d", computeStatus(), WiFi.softAPgetStationNum(), (int)streams,
             (unsigned)fps, (unsigned)(ESP.getFreeHeap() / 1024), cameraOk ? 1 : 0);
  }

  delay(5);
}