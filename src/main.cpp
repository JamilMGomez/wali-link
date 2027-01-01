/*
 * Wali Link - Firmware de automatizacion y alarma para nodos ESP32 + LoRa.
 * Copyright (C) 2026  Jamil Mohamad Messelmani Gomez
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */
#include <Arduino.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <Update.h>
#include <IRremoteESP8266.h>
#include <IRsend.h>
#include <IRac.h>
#include <IRrecv.h>
#include <IRutils.h>
#include <Preferences.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LoRa.h>
#include <time.h>
#include <RTClib.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include "esp_task_wdt.h"
#include "esp_system.h"
#include "esp_idf_version.h"

// --- Monitor serial / modo debug (se puede apagar desde la pestana Registro) ---
// Por defecto encendido (comportamiento actual). Los macros evitan tocar cada
// llamada: una sola comprobacion por print, sin salida cuando esta apagado.
bool debugSerial = true;
#define DBG(...)   do{ if(debugSerial) Serial.print(__VA_ARGS__); }while(0)
#define DBGLN(...) do{ if(debugSerial) Serial.println(__VA_ARGS__); }while(0)
#define DBGF(...)  do{ if(debugSerial) Serial.printf(__VA_ARGS__); }while(0)

// --- Diagnostico de cuelgues/crashes (combinacion liviana) ---
// rtcDiag vive en RAM RTC: sobrevive a un reinicio por crash o watchdog (no al
// corte de energia). El 'magic' valida que trae datos de la corrida anterior.
// En el arranque siguiente, si el reinicio fue anormal, se escribe un archivo
// error_<fecha>-HH-MM-SS.txt en la SD (no en el momento del crash, que es
// inseguro para la SD, sino cuando la tarjeta y el reloj ya estan sanos).
struct DiagRTC { uint32_t magic; uint32_t bootCount; uint32_t uptimeSeg; uint32_t minHeap; uint8_t fase; };
RTC_NOINIT_ATTR DiagRTC rtcDiag;
#define RTC_DIAG_MAGIC 0xD1A6C0DEUL
enum { FASE_SETUP=0, FASE_LOOP, FASE_LORA, FASE_REGLAS, FASE_ALARMA, FASE_SD, FASE_OLED };
const uint32_t DIAG_WDT_SEG = 60;   // watchdog del loop: reinicia si se cuelga > 60 s

RTC_DS1307 rtc;
bool rtcOk = false;
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, 22, 21);
AsyncWebServer server(80);

// --- Credenciales WiFi configurables (en flash) ---
struct RedWiFi { String ssid; String pass; bool manual=false; String ip, gw, mask, dns; };
RedWiFi redes[5];
int cantRedes = 0;
bool forzarAP = false;
String apSufijo = "";   // sufijo aleatorio del AP, estable

// --- Redes ---
// Sin credenciales por defecto: en el primer arranque el nodo queda en modo AP
// hasta que el usuario configure una red WiFi desde Ajustes.
const char* AP_SSID   = "Domotica-ESP32";
const char* AP_PASS   = "ESP32SNPP";
const uint32_t WIFI_TIMEOUT_MS = 15000;

// --- Login web ---
// Credenciales del portal: por defecto admin/ESP32SNPP, editables y persistidas
// en cfg.webUser/webPass. Estas constantes son los valores de FABRICA (a los que
// vuelve la recuperacion por BOOT 30s o por archivo /ResetPass.txt en la SD).
#define DEF_WEB_USER "admin"
#define DEF_WEB_PASS "ESP32SNPP"

// --- SD ---
#define SD_SCK 14
#define SD_MISO 2
#define SD_MOSI 15
#define SD_CS 13
#define SD_FREQ 25000000   // bus SD a 25 MHz (el ESP32 lo corre a ~20 MHz = 80/4). sdBegin() cae a 4 MHz si NO monta;
                           // si monta pero hay "Sin SD"/lecturas raras intermitentes, el cableado no banca: bajar a 20000000/16000000
SPIClass sdSPI(HSPI);

// --- Mutex de la SD (serializa el acceso entre la tarea web y el loop) ---
// Es RECURSIVO: si una tarea que ya tiene la llave entra a otra funcion que
// tambien la pide, no se bloquea a si misma. SdLock es un guardia RAII: toma la
// llave al crearse y la DEVUELVE sola al salir del bloque, por cualquier camino
// (return/fin de ambito) -> imposible olvidarse de devolverla (no hay deadlock
// por falta de give). Si el mutex aun no existe (muy temprano en el boot), no
// bloquea nada. Uso: poner "SdLock _sd;" al inicio de todo bloque que toque la SD.
SemaphoreHandle_t sdMtx = nullptr;
struct SdLock {
  SdLock(){ if(sdMtx) xSemaphoreTakeRecursive(sdMtx, portMAX_DELAY); }
  ~SdLock(){ if(sdMtx) xSemaphoreGiveRecursive(sdMtx); }
};

// Version del firmware: formato AAMMDD.HHMM (fecha/hora de la ultima modificacion).
// Se actualiza automaticamente en cada cambio del codigo.
#define FW_VERSION "270101.1124"
const char* DIR_BASE = "/ESP32_ir-devices";
const char* CFG_DIR  = "/ESP32_config";
const char* CFG_PATH = "/ESP32_config/config.txt";
const char* OWNER_PATH = "/ESP32_config/owner.txt";   // marca de que nodo es "dueño" de esta SD
bool sdAjena = false;        // true si la SD montada pertenece a OTRO nodo
String sdOwnerId = "";       // ID del nodo dueño leido de la SD (para mostrar/avisar)
bool sdOk = false;

Preferences prefs;   // flash interna (NVS) para config sin SD

// --- LoRa ---
#define LORA_SCK 5
#define LORA_MISO 19
#define LORA_MOSI 27
#define LORA_CS 18
#define LORA_RST 23
#define LORA_DIO0 26
#define LORA_BAND 433E6
bool loraOk = false;
uint32_t loraAceptados = 0, loraRechazados = 0;
int ultimoRSSI = 0;
float ultimoSNR = 0;
bool esperandoAck = false;
bool ackRecibido = false;
uint32_t ackEnviadoMs = 0;
const uint32_t ACK_TIMEOUT = 5000;

// --- Reintento NO bloqueante de comandos LoRa con confirmacion por ACK ---
bool     cmdPendActivo   = false;   // hay un comando esperando confirmacion
String   cmdPendFrame    = "";      // frame exacto (con CRC) a (re)enviar
String   cmdPendDest     = "";      // destino (para el log)
String   cmdPendDesc     = "";      // "comando/arg" (para el log)
uint8_t  cmdPendIntentos = 0;       // cuantos envios se hicieron ya
uint32_t cmdPendProxMs   = 0;       // momento del proximo (re)envio
const uint8_t  CMD_MAX_INTENTOS = 3;
const uint32_t CMD_REINTENTO_MS = 600;
// Dedup de recepcion: si llega el MISMO frame (<2s) es un reintento del emisor
uint16_t ultCrcAceptado = 0;
uint32_t ultCrcMs       = 0;

// --- Relay / retransmision por nodos (malla de 1 salto) ---
String   cmdPendCmd = "";   // comando original encolado (para escalar a relay)
String   cmdPendArg = "";   // arg original encolado
uint32_t msgSeq = 0;        // contador para generar IDs de mensaje unicos
#define  SEEN_MAX 24         // IDs recordados (mas holgura para malla multi-salto)
String   seenIds[SEEN_MAX]; // IDs de mensajes ya vistos (anti-duplicado y anti-bucle)
uint8_t  seenIdx = 0;
// Jitter anti-colision: retardo aleatorio antes de retransmitir un frame de malla,
// para que varios nodos que reenvian el mismo mensaje no se pisen en el aire.
#define  RELAY_JITTER_MIN 20
#define  RELAY_JITTER_MAX 160
// Fase 2: confirmacion punta a punta de un envio escalado a relay
bool     relayPendActivo = false;
String   relayPendMsgId  = "";
String   relayPendDesc   = "";
uint32_t relayPendMs     = 0;
const uint32_t RELAY_ACK_TIMEOUT = 4000;
// Cola de reenvios de malla con jitter NO bloqueante: en vez de delay() dentro
// del loop, se guarda el frame con su momento de envio y el loop lo transmite al
// vencer. Todo en contexto del loop (sin carreras).
struct FwdPend { bool activo=false; String frame; uint32_t cuando=0; };
const int FWD_MAX = 6;
FwdPend  fwdCola[FWD_MAX];

// Temporizador de la accion "Accionar rele": estado inicial ahora, estado opuesto al vencer.
// Se re-arma cada vez que la regla vuelve a dispararse (ideal con PIR: mantiene mientras haya movimiento).
bool     releTimerActivo = false;
uint8_t  releTimerEstadoFinal = HIGH;   // valor a escribir en RELE_PIN al vencer
uint32_t releTimerVenceMs = 0;

// Capacidades (nombradas para no repetir el literal en declaraciones e indices)
#define MAX_REGLAS  20     // reglas en RAM (y arrays paralelos indexados por regla)
#define MAX_EVENTOS 15     // buffer circular de chat/eventos

// --- Buffer de mensajes/eventos recibidos (circular, ultimos MAX_EVENTOS) ---
// tipo: "msg"(recibido), "msg_env"(enviado), "estado", "emergencia"
// encab: encabezado de direccion ("Yo -> Remoto"); cuerpo va en texto
// hora: "HH:MM"; rssi/snr solo en recibidos (tieneSig); estadoMsg: confirmacion del enviado
struct EventoLoRa {
  String tipo; String texto; String encab; String hora;
  int rssi=0; float snr=0; bool tieneSig=false;
  uint8_t estadoMsg=0;   // 0=n/a, 1=esperando ACK, 2=confirmado, 3=sin confirmacion (naranja)
  uint32_t tsEnvio=0;    // millis() del envio (solo msg_env, para timeout por mensaje)
};
EventoLoRa bufferEventos[MAX_EVENTOS];
int bufEventoIdx = 0;     // proximo a escribir
int bufEventoCant = 0;    // cuantos hay
// Indice en el buffer circular del i-esimo evento del mas VIEJO al mas nuevo
inline int evIdx(int i){ return (bufEventoIdx - bufEventoCant + i + MAX_EVENTOS*2) % MAX_EVENTOS; }
int ultMsgEnvIdx = -1;    // indice del ultimo msg enviado (para marcar su confirmacion)
uint8_t ultEnvioResultado = 0;  // 0=inactivo,1=esperando,2=confirmado,3=timeout (para la UI de envio)
// Envios LoRa pedidos desde la tarea web: el handler NO transmite (la libreria
// LoRa no es thread-safe); solo encola y el loop transmite y toca bufferEventos.
// shortcut: 1 solo slot; la UI serializa el envio (boton deshabilitado esperando ACK).
volatile bool webTxPend = false;
String   webTxDest = "", webTxCmd = "", webTxArg = "";
volatile bool webBorrarChat = false;   // pedido de borrar el chat (se aplica en el loop)
volatile bool recargarReglasPend = false;   // recargar reglas a RAM: lo hace el loop (no la tarea web)
volatile bool fwUpdatePend = false;          // actualizar firmware desde la SD: lo hace el loop (bloqueante)
volatile bool fwHttpReboot = false;          // reiniciar tras una actualizacion por el portal (OTA HTTP)
volatile bool fwUploadCompleto = false;       // una subida de firmware por el portal termino OK (gatea el 200/reinicio)
String fwHttpErr = "";                        // error de la ultima subida de firmware por el portal
volatile bool alarmaSilenciadaBoot = false;   // el toque de BOOT silencio una alarma local en este press: no disparar regla BOOT al soltar
uint32_t fwUltChunkMs = 0;                     // millis del ultimo chunk de subida OTA; detecta una sesion colgada (desconexion)
volatile bool otaSDActiva = false;             // OTA desde microSD en curso: bloquea una subida por portal concurrente (ambos usan el mismo Update)
volatile bool apStaCambioPend = false;       // aplicar on/off del AP concurrente: lo hace el loop (no la tarea web)
volatile bool flushLogReq = false;           // volcar el log pendiente: lo hace el loop
uint32_t msgNuevos = 0;   // mensajes libres sin leer
bool comunicacionVista = false;   // true cuando el usuario abre la pestana
uint32_t ultimaNotifMs = 0;
bool mostrandoNotif = false;
uint32_t notifDesdeMs = 0;

// --- Emergencia y snooze ---
uint32_t ultimaEmergenciaMs = 0;
const uint32_t EMERGENCIA_INTERVALO = 5000;   // reenvio cada 5s
uint32_t snoozeHastaMs = 0;                    // 0 = sin snooze; si no, hasta cuando callar
// Pausa del sensor de humo tras silenciar: si la alarma se disparo por humo, al
// silenciarla no se vuelve a disparar POR HUMO durante unos minutos (asi el humo
// que aun queda no la reactiva de inmediato). Llama y temperatura siguen activas.
bool alarmaFueHumo = false;                    // la alarma enclavada actual se disparo (al menos) por humo
uint32_t humoPausaHastaMs = 0;                 // no re-disparar por humo hasta este millis()
const uint32_t PAUSA_HUMO_MS = 180000UL;       // 3 minutos de pausa del humo tras silenciar
uint32_t ultimoParpadeoMs = 0;
bool pantallaInvertida = false;

enum ModoRed { MODO_STA, MODO_AP };
ModoRed modoRed = MODO_AP;
bool apSimultActivo = false;   // true si el AP concurrente esta levantado (solo en STA, si cfg.apSimultaneo)
String ipTexto = "";

// ---------- OLED ----------
void mostrar(const char* t, const char* l1, const char* l2, const char* l3){
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB10_tr); u8g2.drawStr(0,14,t);
  u8g2.drawHLine(0,20,128);
  u8g2.setFont(u8g2_font_6x12_tr);
  if(l1) u8g2.drawStr(0,34,l1);
  if(l2) u8g2.drawStr(0,46,l2);
  if(l3) u8g2.drawStr(0,58,l3);
  u8g2.sendBuffer();
}

// ---- Proteccion anti-desgaste del OLED (pixel shift + justificacion) ----
// Cada hora se cambia un pequeno desplazamiento y la justificacion de las
// pantallas informativas que aparecen seguido, para no quemar siempre los
// mismos pixeles y dar uso a los poco usados. El recorte a pantalla evita
// que el texto se corte. Solo afecta a las pantallas rotativas de estado.
int8_t   oledDX = 0, oledDY = 0;
uint8_t  oledJust = 0;   // 0=izquierda  1=centro  2=derecha
void aplicarVarianteBurn(){
  static const int8_t  dx[6] = { 0,  3,  2, -2, -3,  1 };
  static const int8_t  dy[6] = { 0,  1,  2,  1, -1, -2 };
  static const uint8_t jt[6] = { 0,  0,  1,  0,  2,  1 };
  uint8_t i = (uint8_t)((millis() / 3600000UL) % 6);   // cambia cada hora
  oledDX = dx[i]; oledDY = dy[i]; oledJust = jt[i];
}
// Dibuja un texto aplicando la variante vigente. x = posicion base para
// justificacion izquierda; en centro/derecha se recalcula con el ancho.
void oledDraw(int x, int y, const char* s){
  int w = u8g2.getStrWidth(s);
  int X = (oledJust==1) ? (128-w)/2 : (oledJust==2) ? (128-w-2) : x;
  X += oledDX;
  if(X < 0) X = 0; if(X > 128-w) X = 128-w; if(X < 0) X = 0;
  int Y = y + oledDY; if(Y < 7) Y = 7; if(Y > 63) Y = 63;
  u8g2.drawStr(X, Y, s);
}
void oledHLine(int y){ int Y = y + oledDY; if(Y<0) Y=0; if(Y>63) Y=63; u8g2.drawHLine(0, Y, 128); }

// --- Automatismo (reglas) ---
const char* REGLAS_DIR = "/ESP32_Autom_rules";

struct Condicion {
  String tipo;      // TEMP, RANGO_FECHA, HORA, LORA, IR...
  String p1, p2, p3; // parametros (varian segun tipo)
  bool negada;
};
struct Regla {
  String id;             // nombre de archivo
  String nombre;
  bool activa;
  String dispTipo, dispParam;   // disparador
  String operador;              // TODAS / ALGUNA
  Condicion cond[5];            // hasta 5 condiciones
  int cantCond;
  String accTipo, accParam;     // accion
  bool sinSD=false;             // fijada en memoria interna (hasta 3) para correr sin SD
  bool evento=false;            // mostrar el nombre de la regla en los eventos de Alarma al ejecutarse
  uint32_t creada=0;            // numero de creacion (para ordenar por mas nuevo/mas viejo; 0 = reglas viejas sin marca)
};
uint32_t reglaCreadaMax = 0;   // mayor numero de creacion visto (se actualiza al leer reglas)

// --- Motor de reglas ---
uint32_t ultEvalReglas = 0;
const uint32_t EVAL_INTERVALO = 10000;   // evaluar cada 10s
// Anti-re-disparo: guardamos "cuando" se disparo cada regla (por id + marca)
String reglaUltDisparo[MAX_REGLAS];   // "id:marca" de la ultima vez que disparo
int reglaUltDisparoCant = 0;
// --- Reglas en RAM (para no leer SD en cada evaluacion) ---
Regla reglasRAM[MAX_REGLAS];
int cantReglasRAM = 0;

uint32_t ultPitidoDesc = 0;   // ultimo pitido de sensor desconectado

uint32_t ultResyncNTP = 0;
const uint32_t RESYNC_INTERVALO = 86400000UL;   // 24 horas

// Para el cruce de umbral: recordamos si cada regla TEMP estaba "por encima" antes
bool tempCruceAnterior[MAX_REGLAS];   // estado anterior por regla (indice = posicion en reglasRAM)
bool humoCruceAnterior[MAX_REGLAS];   // idem para el disparador por nivel de humo
uint32_t periodicoUltMs[MAX_REGLAS] = {0};   // ultimo disparo del disparador PERIODICO (0 = sin iniciar)
bool arranqueHecho = false;           // true una vez procesados los disparadores ARRANQUE de este arranque
const uint32_t ARRANQUE_GRACE_MS = 18000;   // esperar a que el WiFi (timeout 15s) este listo antes de disparar ARRANQUE

uint32_t pitidoDescHasta = 0;

// --- Pantalla rotativa - globales ---
uint32_t ultRotacion = 0;
const uint32_t ROTACION_MS = 5000;   // 5s por pantalla
int pantallaActual = 0;
const int TOTAL_PANTALLAS = 6;       // hora, red, sensores, lora, lora-msg, sistema
bool pantallaOn = true;
String ultimoLoRaMsg = "";           // ultimo mensaje LoRa recibido (para la pantalla OLED)
uint32_t ultimoLoRaMsgMs = 0;        // momento en que se recibio (para que caduque tras 1 hora)
int pantLoRaMsgPrev = -1;            // deteccion de entrada de la pantalla de mensaje (reseteable desde fuera)
// --- Historial de alarmas (ultimos 5, en RAM) ---
// Buffers fijos (no String) porque se leen desde la tarea web mientras el loop los
// reescribe: con char[] una colision es solo cosmetica, nunca un use-after-free.
struct EventoAlarma { char ts[24]; char razon[56]; };
EventoAlarma histAlarma[5];
int histAlarmaN = 0;      // cuantos eventos hay (0..5)
int histAlarmaPos = 0;    // proximo indice a escribir (circular)
// --- Alerta de incendio remota (recibida por LoRa de otros nodos) ---
// Soporta VARIOS nodos en incendio a la vez: una lista con el origen y la
// vigencia de cada una (se refresca con cada EMERGENCIA; el origen reemite c/5s).
// Intercala una pantalla de incendio entre cada pantalla normal y da 3 bips de
// pre-aviso cada 10 s mientras haya al menos una alerta vigente.
// origen es char[] (no String) a proposito: el endpoint /api/alarma-estado lo lee
// desde la tarea web mientras el loop puede compactar el arreglo; con char[] no
// hay heap que liberar, asi una colision solo daria una lectura cosmetica, nunca
// un use-after-free. (41 = id max 40 + nulo)
struct AlertaIncendio { char origen[41]; uint32_t hasta; };
const int MAX_ALERTAS_INC = 10;
AlertaIncendio alertasIncendio[MAX_ALERTAS_INC];
int cantAlertasIncendio = 0;
const uint32_t ALERTA_INCENDIO_MS = 20000;   // vigencia tras cada EMERGENCIA (el origen reemite c/5s)
bool     mostrarIncendioPant  = false;        // alterna pantalla normal / pantalla de incendio
uint32_t ultBeepIncendio      = 0;
uint32_t beepIncendioInicio   = 0;            // inicio de la secuencia de 3 bips (no bloqueante)

// ¿Hay al menos una alerta de incendio vigente?
bool hayAlertaIncendio(){
  uint32_t now=millis();
  for(int i=0;i<cantAlertasIncendio;i++) if((int32_t)(now-alertasIncendio[i].hasta)<0) return true;
  return false;
}
// Quita de la lista las alertas vencidas (compacta el arreglo)
void purgarAlertasIncendio(){
  uint32_t now=millis(); int w=0;
  for(int i=0;i<cantAlertasIncendio;i++){
    if((int32_t)(now-alertasIncendio[i].hasta)<0){ if(w!=i) alertasIncendio[w]=alertasIncendio[i]; w++; }
  }
  cantAlertasIncendio=w;
}
// Agrega o refresca la alerta de un nodo
void registrarAlertaIncendio(const String& origen){
  for(int i=0;i<cantAlertasIncendio;i++){
    if(origen==alertasIncendio[i].origen){ alertasIncendio[i].hasta=millis()+ALERTA_INCENDIO_MS; return; }
  }
  purgarAlertasIncendio();   // hacer lugar quitando vencidas
  if(cantAlertasIncendio<MAX_ALERTAS_INC){
    strncpy(alertasIncendio[cantAlertasIncendio].origen, origen.c_str(), 40);
    alertasIncendio[cantAlertasIncendio].origen[40]='\0';
    alertasIncendio[cantAlertasIncendio].hasta=millis()+ALERTA_INCENDIO_MS;
    cantAlertasIncendio++;
  }
}
// Quita la alerta de un nodo (al recibir EMERGENCIA_FIN). Devuelve si existia.
bool quitarAlertaIncendio(const String& origen){
  for(int i=0;i<cantAlertasIncendio;i++){
    if(origen==alertasIncendio[i].origen){
      for(int j=i;j<cantAlertasIncendio-1;j++) alertasIncendio[j]=alertasIncendio[j+1];
      cantAlertasIncendio--; return true;
    }
  }
  return false;
}

// --- alarma timeout - globales ---
uint32_t alarmaInicioMs = 0;   // cuando empezo la alarma actual
const uint32_t ALARMA_TIMEOUT = 1800000UL;   // 30 minutos

// Estado anterior de cada pin de señal (para detectar el cambio/cruce)
struct PinSenal { uint8_t pin; bool estadoAnterior; bool inicializado; };
PinSenal pinesSenal[4];
int cantPinesSenal = 0;
// Bloqueo opcional tras disparo por regla PIN (anti-spam, p.ej. PIR):
// indexado por posicion de la regla en reglasRAM. 0 = sin bloqueo activo.
uint32_t reglaPinBloqueoHasta[MAX_REGLAS] = {0};

// ---------- Utilidades ----------
uint16_t crc16(const String& s){
  uint16_t crc=0xFFFF;
  for(uint16_t i=0;i<s.length();i++){
    crc ^= (uint8_t)s[i]<<8;
    for(uint8_t b=0;b<8;b++) crc=(crc&0x8000)?(crc<<1)^0x1021:(crc<<1);
  }
  return crc;
}
String jsonEscape(const String& s){
  String o=""; for(uint16_t i=0;i<s.length();i++){ char c=s[i]; if(c=='"'||c=='\\') o+='\\'; o+=c; } return o;
}
// Escapa para insertar texto en HTML (evita XSS al reflejar datos en paginas servidas en C++).
String htmlEsc(const String& s){
  String o=""; for(uint16_t i=0;i<s.length();i++){ char c=s[i];
    if(c=='&') o+="&amp;"; else if(c=='<') o+="&lt;"; else if(c=='>') o+="&gt;";
    else if(c=='"') o+="&quot;"; else if(c=='\'') o+="&#39;"; else o+=c; }
  return o;
}
String slugDe(const String& fname){
  String s=fname; int b=s.lastIndexOf('/'); if(b>=0) s=s.substring(b+1);
  if(s.endsWith(".txt")) s=s.substring(0,s.length()-4); return s;
}
bool idValido(const String& id){
  if(id.length()==0||id.length()>40) return false;
  for(uint16_t i=0;i<id.length();i++){ char c=id[i]; if(!(isalnum(c)||c=='_'||c=='-')) return false; }
  return true;
}

// ==================== SISTEMA DE CONFIG (Bloque 1) ====================
struct Config {
  bool alarmaActiva = true;
  String miId = "";
  String peers[10];
  int cantPeers = 0;
  int tzOffset = -3;    // zona horaria (Paraguay por defecto)
  bool registroActivo = true;   // registrar eventos si/no
  bool apSimultaneo = false;    // si true: al conectar a WiFi (STA) ADEMAS levanta su propio AP (opt-in)
  bool deteccionLocal = true;   // leer sensores propios si/no
  int loraSF = 9;               // spreading factor
  // LIMITACION CONOCIDA (seguridad): el token viaja en texto plano dentro de CADA trama,
  // asi que NO es autenticacion criptografica: quien escuche una trama por radio aprende el
  // token y podria inyectar comandos. Sirve para evitar interferencia entre nodos ajenas,
  // no contra un atacante decidido. Se acepta a proposito: es un proyecto educativo en entorno
  // fisico controlado y el RTC deriva varios minutos, lo que haria poco fiable un esquema con
  // marca de tiempo (HMAC + ventana). Si algun dia se requiere seguridad real, ver nota en la RX.
  String loraToken = "7A3F";    // token editable
  uint8_t relayTtl = 3;         // saltos maximos de retransmision por nodos (malla)
  String webUser = DEF_WEB_USER;   // usuario del portal (editable)
  String webPass = DEF_WEB_PASS;   // clave del portal (editable)
  String bienvenida = "Domotica SNPP";   // texto de bienvenida
  String tema = "azul";                   // tema de color de la interfaz web
  bool bienvenidaAlterna = false;         // alternar video
  // Pantalla
  int contrasteDia = 255;
  int contrasteNoche = 60;
  int horaDia = 7;      // hora de inicio del dia
  int horaNoche = 20;   // hora de inicio de la noche
  bool apagarHorario = false;
  int apagarDesde = 23;
  int apagarHasta = 6;
  bool invertirPantalla = false;
  int rotacion = 0;     // 0=normal, 2=180 grados
  bool bienvenidaActiva = true;
  bool ntpAuto = false;         // actualizar fecha/hora por red cada 24 h (solo con WiFi)
  bool irTab = true;            // mostrar la pestana de IR en la interfaz
  bool debugSerial = true;      // enviar mensajes al monitor serie (modo debug)
  // Umbrales de alarma (recalibrables desde la interfaz)
  uint16_t humoAlarm = 500;     // valor de humo para alarma total
  uint16_t humoPre   = 400;     // valor de humo para pre-alarma (debe ser < humoAlarm)
  float    tempAlarm = 65.0;    // temperatura para alarma total
  float    tempPre   = 50.0;    // temperatura para pre-alarma (debe ser < tempAlarm)
  // Humo: dos modos combinables. Si ambos quedan OFF, el sensor de humo se apaga.
  bool     humoFijoActivo  = true;   // modo valores fijos (humoPre/humoAlarm) on/off
  bool     humoSaltoActivo = false;  // modo salto repentino (delta en ventana) on/off
  uint16_t humoSaltoPre    = 80;     // salto en puntos para pre-alarma
  uint16_t humoSaltoAlarm  = 150;    // salto en puntos para alarma total (> pre)
  uint16_t humoSaltoSeg    = 30;     // ventana de tiempo del salto, en segundos (max 120)
  // ntfy
  bool ntfyActivo = false;
  String ntfyServidor = "ntfy.sh";
  String ntfyTopico = "";
  bool ntfyHTTPS = false;
  //telegram
  bool tgActivo = false;
  String tgToken = "";
  String tgChatId = "";
};
Config cfg;

// Nombre de la red AP. Si el usuario configuro un LoRa ID propio (p.ej. "Aula") se
// usa ese nombre -> "Aula_0850". Si sigue el autogenerado "ESP32-xxxx" o esta vacio,
// se usa el nombre por defecto -> "Domotica-ESP32_0850". El sufijo "_xxxx" es estable.
String nombreAP(){
  String base = (cfg.miId.length() && !cfg.miId.startsWith("ESP32-")) ? cfg.miId : String(AP_SSID);
  if(base.length() > 26) base = base.substring(0,26);   // deja lugar al sufijo (SSID <= 32)
  return base + "_" + apSufijo;
}
String origenConfig = "";

// --- Limite de intentos de acceso al portal (anti fuerza bruta) ---
// Tras 8 fallos de usuario/clave desde una misma IP, se bloquea esa IP por 30 minutos.
// Se basa en la IP del cliente: a nivel HTTP el nodo no ve la MAC (es de capa de enlace),
// asi que la IP es lo unico que expone cada peticion. El estado vive en RAM (se limpia al reiniciar).
void registrarNivel(uint8_t nivel, const String& evento);   // (definida mas abajo)
struct IntentoAcceso { uint32_t ip=0; uint8_t fallos=0; uint32_t bloqueoHasta=0; uint32_t ultFalloMs=0; uint32_t ultCredHash=0; };
IntentoAcceso intentos[16];
const uint8_t  LOGIN_MAX_FALLOS = 8;
const uint32_t LOGIN_BLOQUEO_MS = 1800000UL;   // 30 minutos
inline bool intentoBloqueado(const IntentoAcceso* e){ return e->bloqueoHasta && ((int32_t)(millis()-e->bloqueoHasta) < 0); }
uint32_t hashCred(const String& s){ uint32_t h=2166136261UL; for(size_t i=0;i<s.length();i++){ h^=(uint8_t)s[i]; h*=16777619UL; } return h; }
// Busqueda de solo lectura: NO crea entrada para IPs desconocidas,
// asi el trafico legitimo (polls, peticiones autenticadas) no ensucia ni desaloja la tabla.
IntentoAcceso* buscarIntento(uint32_t ip){ for(auto& e: intentos) if(e.ip && e.ip==ip) return &e; return nullptr; }
// Obtiene o crea la entrada; al desalojar nunca pisa una IP con bloqueo activo.
IntentoAcceso* obtenerIntento(uint32_t ip){
  for(auto& e: intentos) if(e.ip && e.ip==ip) return &e;
  IntentoAcceso* libre=nullptr; IntentoAcceso* viejo=nullptr;
  for(auto& e: intentos){
    if(e.ip==0){ if(!libre) libre=&e; continue; }
    if(intentoBloqueado(&e)) continue;                      // no desalojar a un bloqueado
    if(!viejo || e.ultFalloMs < viejo->ultFalloMs) viejo=&e;
  }
  IntentoAcceso* v = libre ? libre : viejo;
  if(!v) return nullptr;                                    // tabla llena de bloqueados
  *v = IntentoAcceso(); v->ip=ip; return v;
}
bool ipBloqueada(uint32_t ip){
  IntentoAcceso* e=buscarIntento(ip);
  if(!e) return false;
  if(intentoBloqueado(e)) return true;
  if(e->bloqueoHasta){ e->bloqueoHasta=0; e->fallos=0; }    // bloqueo expirado: limpiar (no re-bloquear con 1 solo fallo)
  return false;
}
void loginFallo(uint32_t ip, uint32_t credHash){
  IntentoAcceso* e=obtenerIntento(ip); if(!e) return;
  if(intentoBloqueado(e)) return;
  // Solo cuenta credenciales DISTINTAS: una pestana vieja reintentando la misma clave mala
  // (p.ej. tras cambiar la contrasena) no suma; la fuerza bruta prueba claves diferentes.
  if(e->fallos && credHash==e->ultCredHash) return;
  e->ultCredHash=credHash; e->ultFalloMs=millis();
  if(e->fallos < 255) e->fallos++;
  if(e->fallos >= LOGIN_MAX_FALLOS){
    e->bloqueoHasta = millis() + LOGIN_BLOQUEO_MS;
    registrarNivel(1, "ACCESO: IP bloqueada 30 min tras intentos fallidos repetidos");
  }
}
void loginOk(uint32_t ip){ IntentoAcceso* e=buscarIntento(ip); if(e){ e->fallos=0; e->bloqueoHasta=0; } }

// Autenticacion del portal en un solo lugar: usar al inicio de cada handler.
// Si falla, responde 401 y sale del handler. Centraliza la politica de acceso.
#define AUTH(r) do{ uint32_t _ip=(uint32_t)(r)->client()->remoteIP(); \
  if(ipBloqueada(_ip)){ (r)->send(429,"text/plain","Demasiados intentos fallidos. Espera 30 minutos."); return; } \
  if(!(r)->authenticate(cfg.webUser.c_str(),cfg.webPass.c_str())){ if((r)->hasHeader("Authorization")) loginFallo(_ip, hashCred((r)->header("Authorization"))); (r)->requestAuthentication(); return; } \
  loginOk(_ip); }while(0)

String cfgACuerpo(){
  String s="";
  s+="alarma_activa:"+String(cfg.alarmaActiva?1:0)+"\n";
  s+="mi_id:"+cfg.miId+"\n";
  s+="tz_offset:"+String(cfg.tzOffset)+"\n";
  s+="registro_activo:"+String(cfg.registroActivo?1:0)+"\n";
  s+="ap_simultaneo:"+String(cfg.apSimultaneo?1:0)+"\n";
  s+="deteccion_local:"+String(cfg.deteccionLocal?1:0)+"\n";
  s+="lora_sf:"+String(cfg.loraSF)+"\n";
  s+="lora_token:"+cfg.loraToken+"\n";
  s+="relay_ttl:"+String(cfg.relayTtl)+"\n";
  s+="web_user:"+cfg.webUser+"\n";
  s+="web_pass:"+cfg.webPass+"\n";
  s+="bienvenida:"+cfg.bienvenida+"\n";
  s+="tema:"+cfg.tema+"\n";
  s+="bienvenida_alt:"+String(cfg.bienvenidaAlterna?1:0)+"\n";
  //pantalla
  s+="contraste_dia:"+String(cfg.contrasteDia)+"\n";
  s+="contraste_noche:"+String(cfg.contrasteNoche)+"\n";
  s+="hora_dia:"+String(cfg.horaDia)+"\n";
  s+="hora_noche:"+String(cfg.horaNoche)+"\n";
  s+="apagar_horario:"+String(cfg.apagarHorario?1:0)+"\n";
  s+="apagar_desde:"+String(cfg.apagarDesde)+"\n";
  s+="apagar_hasta:"+String(cfg.apagarHasta)+"\n";
  s+="invertir:"+String(cfg.invertirPantalla?1:0)+"\n";
  s+="rotacion:"+String(cfg.rotacion)+"\n";
  s+="bienvenida_activa:"+String(cfg.bienvenidaActiva?1:0)+"\n";
  s+="ntp_auto:"+String(cfg.ntpAuto?1:0)+"\n";
  s+="ir_tab:"+String(cfg.irTab?1:0)+"\n";
  s+="debug_serial:"+String(cfg.debugSerial?1:0)+"\n";
  s+="humo_alarm:"+String(cfg.humoAlarm)+"\n";
  s+="humo_pre:"+String(cfg.humoPre)+"\n";
  s+="temp_alarm:"+String(cfg.tempAlarm,1)+"\n";
  s+="temp_pre:"+String(cfg.tempPre,1)+"\n";
  s+="humo_fijo:"+String(cfg.humoFijoActivo?1:0)+"\n";
  s+="humo_salto:"+String(cfg.humoSaltoActivo?1:0)+"\n";
  s+="humo_salto_pre:"+String(cfg.humoSaltoPre)+"\n";
  s+="humo_salto_alarm:"+String(cfg.humoSaltoAlarm)+"\n";
  s+="humo_salto_seg:"+String(cfg.humoSaltoSeg)+"\n";
  for(int i=0;i<cfg.cantPeers;i++) s+="peer:"+cfg.peers[i]+"\n";
  // ntfy
  s+="ntfy_activo:"+String(cfg.ntfyActivo?1:0)+"\n";
  s+="ntfy_servidor:"+cfg.ntfyServidor+"\n";
  s+="ntfy_topico:"+cfg.ntfyTopico+"\n";
  s+="ntfy_https:"+String(cfg.ntfyHTTPS?1:0)+"\n";
  // telegram
  s+="tg_activo:"+String(cfg.tgActivo?1:0)+"\n";
  s+="tg_token:"+cfg.tgToken+"\n";
  s+="tg_chatid:"+cfg.tgChatId+"\n";
  return s;
}
void aplicarCuerpo(const String& cuerpo){
  cfg.cantPeers=0;   // reseteamos peers al leer
  int ini=0;
  while(ini<(int)cuerpo.length()){
    int fin=cuerpo.indexOf('\n',ini); if(fin<0) fin=cuerpo.length();
    String l=cuerpo.substring(ini,fin); l.trim(); ini=fin+1;
    if(l.startsWith("alarma_activa:")) cfg.alarmaActiva=(l.substring(14).toInt()==1);
    else if(l.startsWith("mi_id:")) cfg.miId=l.substring(6);
    else if(l.startsWith("peer:") && cfg.cantPeers<10) cfg.peers[cfg.cantPeers++]=l.substring(5);
    else if(l.startsWith("tz_offset:")) cfg.tzOffset=l.substring(10).toInt();
    else if(l.startsWith("registro_activo:")) cfg.registroActivo=(l.substring(16).toInt()==1);
    else if(l.startsWith("ap_simultaneo:")) cfg.apSimultaneo=(l.substring(14).toInt()==1);
    else if(l.startsWith("deteccion_local:")) cfg.deteccionLocal=(l.substring(16).toInt()==1);
    else if(l.startsWith("lora_sf:")) cfg.loraSF=l.substring(8).toInt();
    else if(l.startsWith("lora_token:")) cfg.loraToken=l.substring(11);
    else if(l.startsWith("relay_ttl:")){ int v=l.substring(10).toInt(); if(v<1)v=1; if(v>6)v=6; cfg.relayTtl=(uint8_t)v; }
    else if(l.startsWith("web_user:")) cfg.webUser=l.substring(9);
    else if(l.startsWith("web_pass:")) cfg.webPass=l.substring(9);
    else if(l.startsWith("bienvenida:")) cfg.bienvenida=l.substring(11);
    else if(l.startsWith("tema:")) cfg.tema=l.substring(5);
    else if(l.startsWith("bienvenida_alt:")) cfg.bienvenidaAlterna=(l.substring(15).toInt()==1);
    //pantalla
    else if(l.startsWith("contraste_dia:")) cfg.contrasteDia=l.substring(14).toInt();
    else if(l.startsWith("contraste_noche:")) cfg.contrasteNoche=l.substring(16).toInt();
    else if(l.startsWith("hora_dia:")) cfg.horaDia=l.substring(9).toInt();
    else if(l.startsWith("hora_noche:")) cfg.horaNoche=l.substring(10).toInt();
    else if(l.startsWith("apagar_horario:")) cfg.apagarHorario=(l.substring(15).toInt()==1);
    else if(l.startsWith("apagar_desde:")) cfg.apagarDesde=l.substring(13).toInt();
    else if(l.startsWith("apagar_hasta:")) cfg.apagarHasta=l.substring(13).toInt();
    else if(l.startsWith("invertir:")) cfg.invertirPantalla=(l.substring(9).toInt()==1);
    else if(l.startsWith("rotacion:")) cfg.rotacion=l.substring(9).toInt();
    else if(l.startsWith("bienvenida_activa:")) cfg.bienvenidaActiva=(l.substring(18).toInt()==1);
    else if(l.startsWith("ntp_auto:")) cfg.ntpAuto=(l.substring(9).toInt()==1);
    else if(l.startsWith("ir_tab:")) cfg.irTab=(l.substring(7).toInt()==1);
    else if(l.startsWith("debug_serial:")) cfg.debugSerial=(l.substring(13).toInt()==1);
    else if(l.startsWith("humo_salto_pre:")) cfg.humoSaltoPre=(uint16_t)l.substring(15).toInt();
    else if(l.startsWith("humo_salto_alarm:")) cfg.humoSaltoAlarm=(uint16_t)l.substring(17).toInt();
    else if(l.startsWith("humo_salto_seg:")) cfg.humoSaltoSeg=(uint16_t)l.substring(15).toInt();
    else if(l.startsWith("humo_salto:")) cfg.humoSaltoActivo=(l.substring(11).toInt()==1);
    else if(l.startsWith("humo_fijo:")) cfg.humoFijoActivo=(l.substring(10).toInt()==1);
    else if(l.startsWith("humo_alarm:")) cfg.humoAlarm=(uint16_t)l.substring(11).toInt();
    else if(l.startsWith("humo_pre:")) cfg.humoPre=(uint16_t)l.substring(9).toInt();
    else if(l.startsWith("temp_alarm:")) cfg.tempAlarm=l.substring(11).toFloat();
    else if(l.startsWith("temp_pre:")) cfg.tempPre=l.substring(9).toFloat();
    // ntfy
    else if(l.startsWith("ntfy_activo:")) cfg.ntfyActivo=(l.substring(12).toInt()==1);
    else if(l.startsWith("ntfy_servidor:")) cfg.ntfyServidor=l.substring(14);
    else if(l.startsWith("ntfy_topico:")) cfg.ntfyTopico=l.substring(12);
    else if(l.startsWith("ntfy_https:")) cfg.ntfyHTTPS=(l.substring(11).toInt()==1);
    // telegram
    else if(l.startsWith("tg_activo:")) cfg.tgActivo=(l.substring(10).toInt()==1);
    else if(l.startsWith("tg_token:")) cfg.tgToken=l.substring(9);
    else if(l.startsWith("tg_chatid:")) cfg.tgChatId=l.substring(10);
  }
}

bool guardarEnSD(){
  if(!sdOk) return false;
  SdLock _sd;
  if(!SD.exists(CFG_DIR)) SD.mkdir(CFG_DIR);
  String cuerpo=cfgACuerpo(); uint16_t crc=crc16(cuerpo);
  File f=SD.open(CFG_PATH,FILE_WRITE); if(!f) return false;
  f.println("#CFG-INICIO v1");
  f.print(cuerpo);
  f.println("crc:"+String(crc,HEX));
  f.println("#CFG-FIN");
  f.close();
  return true;
}
bool leerDeSD(){
  if(!sdOk) return false;
  SdLock _sd;
  if(!SD.exists(CFG_PATH)) return false;
  File f=SD.open(CFG_PATH,FILE_READ); if(!f) return false;
  bool ini=false,fin=false; String cuerpo="",crcLeido="";
  while(f.available()){
    String l=f.readStringUntil('\n'); l.trim();
    if(l=="#CFG-INICIO v1") ini=true;
    else if(l=="#CFG-FIN") fin=true;
    else if(l.startsWith("crc:")) crcLeido=l.substring(4);
    else if(l.length()>0) cuerpo+=l+"\n";
  }
  f.close();
  if(!ini||!fin){ DBGLN("Config SD: falta inicio/fin"); return false; }
  uint16_t crcCalc=crc16(cuerpo);
  uint16_t crcArch=(uint16_t)strtol(crcLeido.c_str(),NULL,16);
  if(crcCalc!=crcArch){ DBGLN("Config SD: checksum invalido"); return false; }
  aplicarCuerpo(cuerpo); return true;
}
bool guardarEnFlash(){
  prefs.begin("cfg",false);   // abrir el namespace ANTES de cualquier put (si no, los put se pierden)
  prefs.putInt("cDia",cfg.contrasteDia);
  prefs.putInt("cNoche",cfg.contrasteNoche);
  prefs.putInt("hDia",cfg.horaDia);
  prefs.putInt("hNoche",cfg.horaNoche);
  prefs.putBool("apHor",cfg.apagarHorario);
  prefs.putInt("apDesde",cfg.apagarDesde);
  prefs.putInt("apHasta",cfg.apagarHasta);
  prefs.putBool("invert",cfg.invertirPantalla);
  prefs.putInt("rotac",cfg.rotacion);
  prefs.putBool("alarmaAct",cfg.alarmaActiva);
  prefs.putString("miId",cfg.miId);
  prefs.putInt("tzOffset",cfg.tzOffset);
  prefs.putBool("regAct",cfg.registroActivo);
  prefs.putBool("apSimul",cfg.apSimultaneo);
  prefs.putBool("detLocal",cfg.deteccionLocal);
  prefs.putInt("loraSF",cfg.loraSF);
  prefs.putString("loraTok",cfg.loraToken);
  prefs.putUChar("relayTtl",cfg.relayTtl);
  prefs.putString("webUser",cfg.webUser);
  prefs.putString("webPass",cfg.webPass);
  prefs.putString("bienv",cfg.bienvenida);
  prefs.putString("tema",cfg.tema);
  prefs.putBool("bienvAlt",cfg.bienvenidaAlterna);
  prefs.putBool("bienvAct",cfg.bienvenidaActiva);
  prefs.putBool("ntpAuto",cfg.ntpAuto);
  prefs.putBool("irTab",cfg.irTab);
  prefs.putBool("dbgSerial",cfg.debugSerial);
  prefs.putUShort("humoAlarm",cfg.humoAlarm);
  prefs.putUShort("humoPre",cfg.humoPre);
  prefs.putFloat("tempAlarm",cfg.tempAlarm);
  prefs.putFloat("tempPre",cfg.tempPre);
  prefs.putBool("humoFijo",cfg.humoFijoActivo);
  prefs.putBool("humoSalto",cfg.humoSaltoActivo);
  prefs.putUShort("humoSaltoPre",cfg.humoSaltoPre);
  prefs.putUShort("humoSaltoAlarm",cfg.humoSaltoAlarm);
  prefs.putUShort("humoSaltoSeg",cfg.humoSaltoSeg);
  //ntfy
  prefs.putBool("ntfyAct",cfg.ntfyActivo);
  prefs.putString("ntfySrv",cfg.ntfyServidor);
  prefs.putString("ntfyTop",cfg.ntfyTopico);
  prefs.putBool("ntfyHttps",cfg.ntfyHTTPS);
  // telegram
  prefs.putBool("tgAct",cfg.tgActivo);
  prefs.putString("tgTok",cfg.tgToken);
  prefs.putString("tgChat",cfg.tgChatId);
  // Guardar peers en flash
  prefs.putInt("cantPeers",cfg.cantPeers);
  for(int i=0;i<cfg.cantPeers;i++) prefs.putString(("peer"+String(i)).c_str(), cfg.peers[i]);
  prefs.putBool("valido",true);
  prefs.end();
  return true;
}
bool leerDeFlash(){
  prefs.begin("cfg",true);
  bool valido=prefs.getBool("valido",false);
  if(valido){
    cfg.contrasteDia=prefs.getInt("cDia",255);
    cfg.contrasteNoche=prefs.getInt("cNoche",60);
    cfg.horaDia=prefs.getInt("hDia",7);
    cfg.horaNoche=prefs.getInt("hNoche",20);
    cfg.apagarHorario=prefs.getBool("apHor",false);
    cfg.apagarDesde=prefs.getInt("apDesde",23);
    cfg.apagarHasta=prefs.getInt("apHasta",6);
    cfg.invertirPantalla=prefs.getBool("invert",false);
    cfg.rotacion=prefs.getInt("rotac",0);
    cfg.alarmaActiva=prefs.getBool("alarmaAct",true);
    cfg.miId=prefs.getString("miId","");
    cfg.tzOffset=prefs.getInt("tzOffset",-3);
    cfg.deteccionLocal=prefs.getBool("detLocal",true);
    cfg.registroActivo=prefs.getBool("regAct",true);
    cfg.apSimultaneo=prefs.getBool("apSimul",false);
    cfg.loraSF=prefs.getInt("loraSF",9);
    cfg.loraToken=prefs.getString("loraTok","7A3F");
    cfg.relayTtl=prefs.getUChar("relayTtl",3); if(cfg.relayTtl<1)cfg.relayTtl=1; if(cfg.relayTtl>6)cfg.relayTtl=6;
    cfg.webUser=prefs.getString("webUser",DEF_WEB_USER);
    cfg.webPass=prefs.getString("webPass",DEF_WEB_PASS);
    cfg.bienvenida=prefs.getString("bienv","Domotica SNPP");
    cfg.tema=prefs.getString("tema","azul");
    cfg.bienvenidaAlterna=prefs.getBool("bienvAlt",false);
    cfg.bienvenidaActiva=prefs.getBool("bienvAct",true);
    cfg.ntpAuto=prefs.getBool("ntpAuto",false);
    cfg.irTab=prefs.getBool("irTab",true);
    cfg.debugSerial=prefs.getBool("dbgSerial",true);
    cfg.humoAlarm=prefs.getUShort("humoAlarm",500);
    cfg.humoPre=prefs.getUShort("humoPre",400);
    cfg.tempAlarm=prefs.getFloat("tempAlarm",65.0);
    cfg.tempPre=prefs.getFloat("tempPre",50.0);
    cfg.humoFijoActivo=prefs.getBool("humoFijo",true);
    cfg.humoSaltoActivo=prefs.getBool("humoSalto",false);
    cfg.humoSaltoPre=prefs.getUShort("humoSaltoPre",80);
    cfg.humoSaltoAlarm=prefs.getUShort("humoSaltoAlarm",150);
    cfg.humoSaltoSeg=prefs.getUShort("humoSaltoSeg",30);
    // ntfy
    cfg.ntfyActivo=prefs.getBool("ntfyAct",false);
    cfg.ntfyServidor=prefs.getString("ntfySrv","ntfy.sh");
    cfg.ntfyTopico=prefs.getString("ntfyTop","");
    cfg.ntfyHTTPS=prefs.getBool("ntfyHttps",false);
    // telegram
    cfg.tgActivo=prefs.getBool("tgAct",false);
    cfg.tgToken=prefs.getString("tgTok","");
    cfg.tgChatId=prefs.getString("tgChat","");
    // Leer peers de flash
    cfg.cantPeers=prefs.getInt("cantPeers",0);
    if(cfg.cantPeers>10) cfg.cantPeers=10;
    for(int i=0;i<cfg.cantPeers;i++) cfg.peers[i]=prefs.getString(("peer"+String(i)).c_str(), "");
  }
  prefs.end();
  return valido;
}
void borrarFlash(){ prefs.begin("cfg",false); prefs.clear(); prefs.end(); }

bool guardarConfig();   // forward declaration
void cargarConfig(){
  bool hayFlash = leerDeFlash();   // la flash es la fuente de verdad

  if(hayFlash){
    origenConfig = "Flash";
    // Si hay SD, la sincronizamos (escribimos la config de flash a la SD)
    if(sdOk){ guardarEnSD(); origenConfig="Flash (SD sincronizada)"; }
  } else {
    // Primera vez sin config en flash: intentar leer de SD (migracion inicial)
    if(sdOk && leerDeSD()){
      guardarEnFlash();   // copiamos la config de SD a flash
      origenConfig="Migrada SD->Flash";
    } else {
      // No hay config en ningun lado: valores por defecto, guardar
      guardarEnFlash();
      if(sdOk) guardarEnSD();
      origenConfig="Nueva";
    }
  }

  // Autogenerar ID si esta vacio (siempre)
  if(cfg.miId.length()==0){
    char buf[16]; snprintf(buf,sizeof(buf),"ESP32-%04X",(uint16_t)(esp_random()&0xFFFF));
    cfg.miId=String(buf);
    guardarConfig();
    DBGLN("ID autogenerado: "+cfg.miId);
  }
}
bool guardarConfig(){
  bool okFlash = guardarEnFlash();   // SIEMPRE a flash
  if(sdOk) guardarEnSD();            // y a SD si está (espejo)
  return okFlash;
}
// =====================================================================

// ---------- Muleta: dispositivos IR de ejemplo ----------

// ---------- Lectura IR para la web ----------
bool infoDispositivo(const String& path, String& nombre, String& tipo){
  SdLock _sd;
  File f=SD.open(path,FILE_READ); if(!f) return false;
  nombre=""; tipo=""; int n=0;
  while(f.available() && n<12){
    String l=f.readStringUntil('\n'); l.trim();
    if(l.startsWith("nombre:")){ nombre=l.substring(7); n++; }
    else if(l.startsWith("tipo:")){ tipo=l.substring(5); n++; }
    if(nombre.length() && tipo.length()) break;
  }
  f.close();
  return nombre.length()>0 && tipo.length()>0;
}
bool esCompleto(const String& path){
  SdLock _sd;
  File f=SD.open(path,FILE_READ); if(!f) return false;
  bool fin=false;
  while(f.available()){ String l=f.readStringUntil('\n'); l.trim(); if(l=="#IR-FIN"){ fin=true; break; } }
  f.close(); return fin;
}
String jsonDispositivos(){
  SdLock _sd;
  String j="["; bool primero=true;
  File dir=SD.open(DIR_BASE);
  if(dir){
    File e=dir.openNextFile();
    while(e){
      if(!e.isDirectory()){
        String slug=slugDe(String(e.name()));
        String full=String(DIR_BASE)+"/"+slug+".txt";
        String nom,tipo;
        if(infoDispositivo(full,nom,tipo) && esCompleto(full)){
          if(!primero) j+=","; primero=false;
          j+="{\"id\":\""+slug+"\",\"nombre\":\""+jsonEscape(nom)+"\",\"tipo\":\""+tipo+"\"}";
        }
      }
      e=dir.openNextFile();
    }
    dir.close();
  }
  j+="]"; return j;
}
String jsonDetalle(const String& id){
  SdLock _sd;
  String full=String(DIR_BASE)+"/"+id+".txt";
  File f=SD.open(full,FILE_READ);
  if(!f) return "{\"error\":\"no encontrado\"}";
  String nombre="",tipo=""; int columnas=2;
  String pw="off",tp="24",md="frio",fn="auto";
  String botones="["; bool primerBot=true; bool enBoton=false;
  while(f.available()){
    String l=f.readStringUntil('\n'); l.trim();
    if(l=="#BOTON"){ enBoton=true; continue; }
    if(l=="#IR-DEVICE v1"||l=="#IR-FIN") continue;
    if(!enBoton){
      if(l.startsWith("nombre:")) nombre=l.substring(7);
      else if(l.startsWith("tipo:")) tipo=l.substring(5);
      else if(l.startsWith("columnas:")) columnas=l.substring(9).toInt();
      else if(l.startsWith("estado_power:")) pw=l.substring(13);
      else if(l.startsWith("estado_temp:")) tp=l.substring(12);
      else if(l.startsWith("estado_modo:")) md=l.substring(12);
      else if(l.startsWith("estado_fan:")) fn=l.substring(11);
    } else {
      if(l.startsWith("nombre:")){
        if(!primerBot) botones+=","; primerBot=false;
        botones+="\""+jsonEscape(l.substring(7))+"\"";
      }
    }
  }
  f.close();
  botones+="]";
  String j="{\"nombre\":\""+jsonEscape(nombre)+"\",\"tipo\":\""+tipo+"\",\"columnas\":"+String(columnas);
  if(tipo=="AC")
    j+=",\"estado\":{\"power\":\""+pw+"\",\"temp\":\""+tp+"\",\"modo\":\""+md+"\",\"fan\":\""+fn+"\"}";
  else
    j+=",\"botones\":"+botones;
  j+="}"; return j;
}

// ---------- Pagina web ----------
const char PAGINA[] PROGMEM = R"HTML(
<!DOCTYPE html><html lang="es"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<link rel="icon" href="data:image/svg+xml,<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 32 32'><rect width='32' height='32' rx='6' fill='%230f3460'/><text x='16' y='24' font-size='22' font-family='monospace' font-weight='bold' text-anchor='middle' fill='%23ffffff'>J</text></svg>">
<title>Domotica ESP32</title>
<style>
 /* ===== Paletas de tema (6). El azul es el :root por defecto. ===== */
 :root{--bg:#1a1a2e;--card:#16213e;--accent:#0f3460;--accent2:#533483;--hi:#e94560;--info:#9ad}
 /* Colores semanticos de estado: iguales en todos los temas (significado). */
 :root{--ok:#157a40;--danger:#b0322e;--warn:#c8862a;--muted:#8a8a8a;--aviso:#ee99aa}
 body[data-theme="contraste"]{--bg:#000000;--card:#0c0c0c;--accent:#1565c0;--accent2:#6a1b9a;--hi:#ffeb3b;--info:#ffffff}
 body[data-theme="verde"]{--bg:#0e1f17;--card:#13301f;--accent:#1b5e20;--accent2:#00695c;--hi:#26a69a;--info:#9fd8c0}
 body[data-theme="ambar"]{--bg:#241c10;--card:#392d14;--accent:#8a5a00;--accent2:#a15c00;--hi:#ffb300;--info:#e6cfa0}
 body[data-theme="purpura"]{--bg:#160c2e;--card:#231544;--accent:#4527a0;--accent2:#7b1fa2;--hi:#b388ff;--info:#cdb8ff}
 body[data-theme="gris"]{--bg:#1b1b1b;--card:#272727;--accent:#3d3d3d;--accent2:#555555;--hi:#9e9e9e;--info:#cfcfcf}
 body{font-family:sans-serif;margin:0;background:var(--bg);color:#eee}
 header{background:var(--accent);padding:14px;text-align:center;font-size:1.2em}
 .tabs{display:flex;flex-wrap:wrap;background:var(--card)}
 .tabs button{flex:1;padding:12px;background:var(--card);color:var(--muted);border:none;font-size:.82em}
 .tabs button.activo{background:var(--accent);color:#fff;border-bottom:3px solid var(--hi)}
 .panel{display:none;padding:16px}.panel.activo{display:block}
 /* Tope de ancho: en pantallas anchas el contenido no se estira de borde a borde,
    queda centrado y legible (evita lineas de texto larguisimas y botones muy separados). */
 /* La barra superior y las pestañas van a ancho completo (exentas del tope); solo el contenido se centra a 880px. */
 .panel, #fw-footer{max-width:880px;margin-left:auto;margin-right:auto}
 .vacio{color:var(--muted);font-style:italic;text-align:center;margin-top:20px}
 /* Botones de accion grandes: en movil ocupan el ancho; en pantallas anchas se topan a 420px y se centran (no se estiran de borde a borde). */
 .opcion{display:block;width:100%;max-width:420px;padding:18px;margin:10px auto;background:var(--accent);color:#fff;border:none;border-radius:8px;font-size:1em}
 .item-disp{display:block;width:100%;padding:14px;margin:6px 0;background:var(--card);color:#fff;border:1px solid var(--accent);border-radius:8px;text-align:left}
 .volver{background:none;color:var(--hi);border:none;padding:6px 0;font-size:.9em}
 .dev-head{display:flex;justify-content:space-between;align-items:center;margin-top:6px}
 .dev-head span{font-size:1.1em;font-weight:bold}
 .ajustes-btn{background:var(--accent2);color:#fff;border:none;border-radius:8px;padding:10px 14px}
 .info{color:var(--info);font-size:.82em}
 .grid{display:grid;gap:8px;margin-top:12px}
 .btn-ir{padding:16px 6px;background:var(--accent);color:#fff;border:none;border-radius:8px;font-size:.82em}
 .btn-ir:active{background:var(--hi)}
 .estado-grande{padding:20px;border-radius:40px;text-align:center;font-size:1.2em;font-weight:bold;margin:14px 0;border:3px solid rgba(255,255,255,0.2)} .est-on{background:var(--ok);color:#fff}
 .est-off{background:var(--danger);color:#fff}
  .chip{padding:3px 8px;border-radius:12px;font-size:12px;color:#fff;font-weight:bold;border:1px solid rgba(255,255,255,0.35)}
 .chip-gris{background:#444}
 .chip-verde{background:var(--ok)}
 .chip-amarillo{background:#9c7a1a}
 .chip-rojo{background:var(--danger)}
 .chip-azul{background:#1565c0}
 .chip-msg{background:var(--hi)}
 .chip-naranja{background:#cf6412}
 .barra-item{color:#cde;font-size:13px}
 .barra-msg{background:var(--hi);color:#fff;padding:2px 7px;border-radius:10px;font-size:12px;font-weight:bold}
 /* estilo de lista de dispositivos en ajustes */
  .fila-item{
  display:flex;
  justify-content:space-between;
  align-items:center;
  gap:8px;
  background:var(--card);
  border:1px solid var(--accent);
  border-radius:8px;
  padding:10px;
  margin:6px 0;
  box-sizing:border-box;
  width:100%;
 }
 .fila-item span, .fila-item b{
  flex:1;
  min-width:0;
  overflow:hidden;
  text-overflow:ellipsis;
  white-space:nowrap;
 }
 .fila-item button{
  flex-shrink:0;
 }
 /* Contenedor de opciones en columnas responsive */
 .opciones-grid{display:grid;grid-template-columns:1fr;gap:0}
 .opciones-grid .opcion{margin:6px 0}
 @media(min-width:600px){
  .opciones-grid{grid-template-columns:1fr 1fr;gap:10px}
 }
 @media(min-width:900px){
  .opciones-grid{grid-template-columns:1fr 1fr 1fr;gap:10px}
  /* variante de 2 botones: mantiene el ancho y los centra (no deja columna vacia) */
  .opciones-grid.dos{grid-template-columns:32% 32%;justify-content:center}
 }
 
 .aj-sec{border:1px solid var(--accent);border-radius:8px;margin:8px 0;background:var(--bg);overflow:hidden}
 .aj-sec>summary{padding:12px 14px;cursor:pointer;font-weight:bold;color:var(--info);list-style:none;user-select:none;background:var(--card)}
 .aj-sec>summary::-webkit-details-marker{display:none}
 .aj-sec>summary::before{content:'\25B6  ';font-size:.82em}
 .aj-sec[open]>summary::before{content:'\25BC  '}
 .aj-sec[open]>summary{border-bottom:1px solid var(--accent);background:#1a2a4a}
 .aj-body{padding:10px 14px 14px 14px}
 .aj-body input,.aj-body select,.aj-body textarea{max-width:100%;box-sizing:border-box}
 .aj-body button,.aj-body .opcion{box-sizing:border-box}
 .aj-body .fila-item{box-sizing:border-box}
 /* ===== Diagrama de pines (tablero HTML) ===== */
 .diag-board{max-width:600px;margin:0 auto;font-size:.82em}
 .diag-top,.diag-bot{text-align:center;color:var(--info);font-size:.82em;letter-spacing:2px;padding:4px;opacity:.8}
 .diag-rowarea{display:flex;align-items:stretch;justify-content:center}
 .diag-col{display:flex;flex-direction:column;gap:5px;padding:6px 0}
 .diag-left{align-items:flex-end}
 .diag-right{align-items:flex-start}
 .pinrow{display:flex;align-items:center;gap:7px;white-space:nowrap}
 .pinrow .num{font-weight:700;color:var(--info);min-width:26px;text-align:center;background:var(--accent);border-radius:4px;padding:1px 5px}
 .pinrow .fn{color:var(--info)}
 .diag-pcb{background:var(--card);border:2px solid var(--accent2);border-radius:8px;min-width:72px;display:flex;flex-direction:column;align-items:center;justify-content:center;text-align:center;font-weight:700;color:var(--info);line-height:1.35;margin:0 3px}
 .diag-pcb small{font-weight:400;opacity:.75}
 .dg-dot{width:12px;height:12px;border-radius:50%;flex:none;display:inline-block;border:1px solid rgba(255,255,255,.18)}
 .dg-dot.on,.dg-dot.ok{background:#2ecc71}
 .dg-dot.off{background:#6b6b6b}
 .dg-dot.det{background:#e74c3c}   /* Alarma: color fijo (rojo) para que no se confunda con el tema */
 .dg-dot.bus{background:#3a6ea5}
 .dg-dot.ir{background:#9b59b6}
 .dg-dot.aut{background:#e6a23c}
 .dg-dot.na{background:transparent;border:1px solid #666}
 .diag-legend{display:flex;flex-wrap:wrap;gap:10px 14px;justify-content:center;margin-top:12px;font-size:.82em;color:var(--info)}
 .diag-legend span{display:inline-flex;align-items:center;gap:5px}
</style></head><body>
<header id="barra" style="display:flex;justify-content:space-between;align-items:center;padding:6px 10px;font-size:13px;white-space:nowrap;overflow:hidden">
 <div id="barra-izq" style="display:flex;gap:8px;align-items:center;overflow:hidden"></div>
 <div id="barra-der" style="display:flex;gap:5px;align-items:center"></div>
</header>
<div class="tabs">
 <button class="activo" onclick="verTab(1,this)">Alarma</button>
 <button onclick="verTab(2,this)">Automatismo</button>
 <button onclick="verTab(3,this)">LoRa</button>
 <button id="tab-ir" onclick="verTab(0,this)">IR</button>
 <button onclick="verTab(4,this)">Ajustes</button>
 <button onclick="verTab(5,this)">Estado</button>
</div>

<div class="panel">
 <div id="ir-home">
  <h3>Infrarrojo</h3>
  <p class="info" style="margin:6px 0 14px">Controle remotamente por infrarrojo sus dispositivos como aires acondicionados, TVs y mas. Para clonar un control remoto, vaya a "Agregar nuevo dispositivo" &gt; "Buscar por recepcion IR", elija una de las dos opciones, apunte su control remoto al receptor IR y siga los pasos.</p>
  <div class="opciones-grid dos">
   <button class="opcion" onclick="verDispositivos()">Dispositivos registrados</button>
   <button class="opcion" onclick="agregar()">Agregar nuevo dispositivo</button>
  </div>
 </div>
 <div id="ir-list" style="display:none">
  <button class="volver" onclick="irInicio()">&larr; Volver</button>
  <h3>Dispositivos registrados</h3>
  <div id="lista-disp">Cargando...</div>
  <div id="sep-incompletos" style="display:none">
   <hr style="border-color:var(--accent2);margin:18px 0 8px">
   <p style="color:var(--aviso); font-size:.9em; margin:4px 0">Incompletos</p>
   <div id="lista-incompletos"></div>
  </div>
 </div>
 <div id="ir-dev" style="display:none">
  <button class="volver" onclick="verDispositivos()">&larr; Volver</button>
  <div class="dev-head"><span id="dev-nombre"></span>
   <button class="ajustes-btn" onclick="ajustes()">Ajustes</button></div>
  <p id="dev-info" class="info"></p>
  <div id="dev-grid" class="grid"></div>
 </div>
 <div id="ir-ajustes" style="display:none">
  <button class="volver" onclick="volverDeAjustes()">&larr; Volver</button>
  <h3 id="aj-titulo">Ajustes</h3>
  <div id="aj-area"></div>
 </div>
 <div id="ir-dev-add" style="display:none">
  <button class="volver" onclick="irInicio()">&larr; Volver</button>
  <h3>Agregar nuevo dispositivo</h3>
  <div class="opciones-grid">
   <button class="opcion" onclick="verAires()">Aires Acondicionados</button>
   <button class="opcion" onclick="verImportar()">Importar dispositivo</button>
   <button class="opcion" onclick="modoRecepcion(this)">Buscar por recepcion IR</button>
  </div>
  <div id="recepcion" style="display:none;margin-top:14px">
   <p>Elegi el metodo de captura:</p>
   <button class="opcion" onclick="iniciarMapeoProto()">Reconocimiento por protocolo</button>
   <button class="opcion" onclick="iniciarMapeo()">RAW: clonado en crudo</button>
   <p class="info">Protocolo: mejor alcance, solo dispositivos reconocidos. RAW: universal, menor alcance.</p>
  </div>
 </div>
 <div id="ir-import" style="display:none">
 <button class="volver" onclick="irShow(irDevAdd)">&larr; Volver</button>
  <div class="dev-head"><span>Importar dispositivo</span>
   <button class="ajustes-btn" onclick="verAyudaImport()">Ayuda</button></div>
  <p class="info">Pega el dispositivo en formato:<br>nombre: ...<br>columnas: 2-4<br>boton: Nombre | PROTO | HEX | BITS</p>
  <textarea id="import-txt" style="width:95%;height:160px;background:var(--card);color:#eee;border:1px solid var(--accent);padding:8px"></textarea>
  <button class="opcion" onclick="hacerImport()">Importar</button>
  <p id="import-info" class="info"></p>
  <hr style="border-color:var(--accent2);margin:16px 0 10px">
  <p class="info" style="margin:0 0 8px">&iquest;No ten&eacute;s el texto? Gener&aacute;lo en tu PC a partir de archivos <b>.ir</b> (Flipper Zero) o <b>.csv</b> (IRDB) con el script importador (requiere Python 3):</p>
  <div class="opciones-grid">
   <button class="opcion" onclick="bajarScriptIR('win')">Script importador Windows</button>
   <button class="opcion" onclick="bajarScriptIR('linux')">Script importador GNU/Linux</button>
  </div>
 </div>
 <div id="ir-ayuda" style="display:none">
  <button class="volver" onclick="irShow(irImport)">&larr; Volver</button>
  <h3>Ayuda: crear un control personalizado</h3>
  <div id="ayuda-area"></div>
 </div>
 <div id="ir-aires" style="display:none">
  <button class="volver" onclick="irShow(irDevAdd)">&larr; Volver</button>
  <h3>Aires Acondicionados</h3>
  <p class="info">Elegi un protocolo y proba Power apuntando al aire. Si responde, crea el dispositivo.</p>
  <div id="aires-lista"></div>
  <hr style="border-color:var(--accent2);margin:18px 0">
  <button class="opcion" onclick="detectarAire()">Detectar protocolo del aire</button>
  <p id="aires-det" class="info"></p>
 </div>
</div>
<div id="ir-map" style="display:none">
  <button class="volver" onclick="cancelarMapeo()">&larr; Cancelar</button>
  <h3 id="map-titulo">Mapeo de botones</h3>
  <div id="map-area"></div>
</div>

<div class="panel activo">
 <h3>Alarma de Incendio</h3>
 <div id="alarma-estado" class="estado-grande est-on">Cargando...</div>
 <button class="opcion" id="btn-alarma" onclick="toggleAlarma()">Cargando...</button>
 <div id="alarma-acc-off" style="display:none;margin-top:8px">
  <button class="opcion" style="background:var(--warn);color:#000" onclick="alarmaReset()">Silenciar / Resetear alarma</button>
 </div>
 <div id="alarma-sensores" style="display:none">
  <hr style="border-color:var(--accent2);margin:14px 0">
  <p><b>Sensores en vivo</b>
   <button class="ajustes-btn" id="btn-hold" style="float:right" onclick="toggleHold()">Hold</button></p>
  <p class="info" id="sens-humo">Humo: --</p>
  <p class="info" id="sens-llama">Llama: --</p>
  <p class="info" id="sens-temp">Temp: --</p>
  <p class="info" id="sens-est">Estado: --</p>
  <div class="opciones-grid">
   <button class="opcion" style="background:var(--warn);color:#000" onclick="alarmaReset()">Silenciar / Resetear</button>
   <button class="opcion" style="background:var(--accent)" onclick="alarmaPrueba()">Probar alarma</button>
   <button class="opcion" id="btn-snooze" style="background:var(--accent2)" onclick="snoozeCiclo()">Silenciado temporizado</button>
  </div>
  <details class="aj-sec" id="recal-sec" style="margin-top:14px"><summary>Recalibrar sensores</summary>
  <div class="aj-body">
   <p class="info">Defina a partir de que valor se activa la pre-alarma y la alarma total. Observe los valores en vivo de arriba para elegir un numero adecuado. La pre-alarma debe ser menor que la alarma total.</p>
   <p class="info" style="margin-top:12px"><b>Humo (sensor MQ-2)</b></p>

   <div style="display:flex;align-items:center;gap:10px;margin-top:6px">
    <b class="info">Valores fijos de alarma</b>
    <button class="ajustes-btn" id="cal-fijo-btn" onclick="toggleCalFijo()">--</button>
   </div>
   <p class="info" style="font-size:.82em">Dispara cuando el valor del sensor supera estos numeros.</p>
   <div style="display:flex;gap:8px;flex-wrap:wrap">
    <label class="info" style="flex:1">Pre-alarma<br><input type="number" id="cal-humo-pre" min="0" max="4095" style="width:95%;padding:6px"></label>
    <label class="info" style="flex:1">Alarma total<br><input type="number" id="cal-humo-alarm" min="0" max="4095" style="width:95%;padding:6px"></label>
   </div>

   <div style="display:flex;align-items:center;gap:10px;margin-top:16px">
    <b class="info">Umbral de saltos repentinos</b>
    <button class="ajustes-btn" id="cal-salto-btn" onclick="toggleCalSalto()">--</button>
   </div>
   <p class="info" style="font-size:.82em">Dispara por el aumento brusco respecto al nivel reciente.</p>
   <div style="display:flex;gap:8px;flex-wrap:wrap">
    <label class="info" style="flex:1">Salto pre-alarma<br><input type="number" id="cal-salto-pre" min="1" max="4095" style="width:95%;padding:6px"></label>
    <label class="info" style="flex:1">Salto alarma<br><input type="number" id="cal-salto-alarm" min="1" max="4095" style="width:95%;padding:6px"></label>
    <label class="info" style="flex:1">Tiempo (s)<br><input type="number" id="cal-salto-seg" min="1" max="120" style="width:95%;padding:6px"></label>
   </div>
   <p class="info" style="font-size:.82em;color:var(--aviso)">Si ambos modos quedan en OFF, el sensor de humo se desactiva.</p>

   <hr style="border-color:var(--accent2);margin:12px 0">
   <p class="info" style="margin-top:12px"><b>Temperatura (sensor DS18B20, &deg;C)</b></p>
   <div style="display:flex;gap:8px;flex-wrap:wrap">
    <label class="info" style="flex:1">Pre-alarma<br><input type="number" id="cal-temp-pre" step="0.5" style="width:95%;padding:6px"></label>
    <label class="info" style="flex:1">Alarma total<br><input type="number" id="cal-temp-alarm" step="0.5" style="width:95%;padding:6px"></label>
   </div>
   <button class="opcion" style="background:var(--ok);margin-top:14px" onclick="guardarUmbrales()">Guardar Valores</button>
  </div></details>
  <div id="hist-alarma" style="margin-top:14px"></div>
  </div>
 <p class="info" id="alarma-nota"></p>
</div>

<div class="panel">
 <h3 style="display:flex;justify-content:space-between;align-items:center;gap:8px">Automatismo
  <button class="ajustes-btn" id="btn-orden-reglas" style="margin:0;font-weight:normal;font-size:.72em" onclick="cambiarOrdenReglas()">Orden: Alfabetico</button></h3>
 <div id="autom-lista-vista">
  <p class="info">Reglas: cuando pasa un disparador (y se cumplen las condiciones), se ejecuta una accion.</p>
  <button class="opcion" onclick="mostrarFormRegla()">+ Crear regla</button>
  <div id="reglas-lista" style="margin-top:12px">Cargando...</div>
 </div>
 <div id="autom-form-vista" style="display:none">
  <button class="volver" onclick="ocultarFormRegla()">&larr; Cancelar</button>
  <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap">
   <h4 style="margin:0">Nueva regla</h4>
   <button type="button" id="rg-sinsd-btn" class="ajustes-btn" style="cursor:pointer" title="Guarda esta regla en la memoria interna para que siga funcionando si falla la MicroSD (hasta 3)" onclick="toggleReglaSinSD()">Disponible sin SD: OFF</button>
  </div>
  <label class="info" style="display:block;margin:10px 0 0"><input type="checkbox" id="rg-evento"> Mostrar el nombre de esta regla en los eventos de la pestaña Alarma al ejecutarse</label>
  <p class="info">Nombre:</p>
  <input id="rg-nombre" style="width:90%;padding:8px" placeholder="Ej: Aire al mediodia">

  <hr style="border-color:var(--accent2);margin:32px 0 14px">
  <p class="info" style="margin:0"><b>Disparador</b> (que activa la regla):</p>
  <select id="rg-dtipo" onchange="actualizarCamposDisp()" style="width:90%;padding:8px">
   <option value="HORA">Hora</option>
   <option value="FECHA">En fecha y hora exacta</option>
   <option value="TEMP">Cuando la temperatura cruza un valor</option>
   <option value="HUMO">Cuando el humo cruza un valor</option>
   <option value="PERIODICO">Cada cierto tiempo (periodico)</option>
   <option value="ARRANQUE">Al iniciar</option>
   <option value="BOOT">Botón BOOT (toque corto)</option>
   <option value="LORA">Al recibir un comando LoRa</option>
   <option value="ALARMA">Cuando la alarma de incendio</option>
   <option value="PIN">Señal de pin (NA/NC)</option>
  </select>
  <div id="rg-disp-campos" style="margin-top:8px"></div>

  <hr style="border-color:var(--accent2);margin:32px 0 14px">
  <p class="info" style="margin:0"><b>Condiciones</b> (opcionales, se verifican al dispararse):</p>
  <div style="margin:4px 0">
   Combinar con:
   <select id="rg-op" style="padding:6px">
    <option value="TODAS">TODAS (Y)</option>
    <option value="ALGUNA">ALGUNA (O)</option>
   </select>
  </div>
  <div id="rg-cond-lista"></div>
  <button class="ajustes-btn" onclick="agregarCondicion()">+ Agregar condicion</button>

  <hr style="border-color:var(--accent2);margin:32px 0 14px">
  <p class="info" style="margin:0"><b>Accion</b> (que se ejecuta):</p>
  <select id="rg-atipo" onchange="actualizarCamposAcc()" style="width:90%;padding:8px">
   <option value="IR">Enviar comando IR</option>
   <option value="ALARMA">Activar/desactivar alarma</option>
   <option value="RELE">Accionar rele</option>
   <option value="SALIDA25">Accionar salida GPIO25 (si IR desactivado)</option>
   <option value="LORA">Enviar comando LoRa</option>
   <option value="NOTIFICAR">Enviar notificacion (ntfy/Telegram)</option>
   <option value="REINICIAR">Reiniciar (solo LoRa)</option>
   <option value="ALARMA_SONAR">Hacer sonar la alarma de incendio</option>
   <option value="ALARMA_RESET">Silenciar / resetear alarma</option>
   <option value="FORZAR_AP">Forzar modo AP y reiniciar</option>
   <option value="WIFI">Conmutar WiFi (STA / STA+AP)</option>
  </select>
  <div id="rg-acc-campos" style="margin-top:8px"></div>

  <button class="opcion" style="background:var(--ok);margin-top:16px" onclick="guardarRegla()">Guardar regla</button>
 </div>
</div>

<div class="panel">
 <h3>Comunicacion Long Range</h3>
 <p class="info" style="margin:8px 0"><b>Destinatario:</b> <select id="cmd-dest" style="padding:6px"></select></p>
 <hr style="border-color:var(--accent2)">
 <!-- Chat -->
 <div style="display:flex;justify-content:space-between;align-items:center">
  <b>Chat</b>
  <button class="ajustes-btn" style="background:var(--danger);margin:0" onclick="borrarChat()">Borrar chat</button>
 </div>
 <div id="com-chat" style="max-height:200px;overflow-y:auto;background:var(--card);border:1px solid var(--accent);border-radius:8px;padding:8px;margin:6px 0">Cargando...</div>
 <!-- 2. Enviar mensaje -->
 <hr style="border-color:var(--accent2)">
 <b>Enviar mensaje</b>
 <textarea id="com-txt" maxlength="200" style="width:95%;height:60px;background:var(--card);color:#eee;border:1px solid var(--accent);padding:6px" placeholder="Mensaje (max 200 caracteres)"></textarea>
 <button class="opcion" onclick="comEnviarMsg()">Enviar mensaje</button>
 <!-- 3. Comandos -->
 <hr style="border-color:var(--accent2)">
 <b>Comandos</b>
 <div class="opciones-grid">
  <button class="opcion" onclick="comCmd('ALARMA_ON','')">Activar alarma remota</button>
  <button class="opcion" onclick="comCmd('ALARMA_OFF','')">Desactivar alarma remota</button>
  <button class="opcion" onclick="comCmd('ESTADO','')">Consultar estado</button>
 </div>
 <p class="info" style="margin-top:12px">Comandos personalizados:</p>
 <div id="cmd-personalizados"></div>
 <button class="ajustes-btn" onclick="agregarComando()">+ Anadir comando</button>
 <hr style="border-color:var(--accent2)">
 <b>Eventos</b>
 <div id="com-eventos-lista" style="max-height:120px;overflow-y:auto;background:var(--card);border:1px solid var(--accent);border-radius:8px;padding:8px;margin:6px 0">--</div>
</div>

<div class="panel">
 <h3>Ajustes</h3>
 <details class="aj-sec"><summary>Identidad LoRa</summary>
 <div class="aj-body">
 <p class="info">Mi ID en la red:</p>
 <input id="aj-miid" style="width:60%;padding:8px" placeholder="Mi ID">
 <button class="ajustes-btn" onclick="guardarMiId()">Guardar</button>
 <p class="info" style="margin-top:14px">Nodos conocidas:</p>
 <div id="aj-peers"></div>
 <input id="aj-nuevopeer" style="width:60%;padding:8px" placeholder="ID de otro nodo">
 <button class="ajustes-btn" onclick="agregarPeer()">Anadir nodo</button>
 </div></details>
 <details class="aj-sec"><summary>Parametros de radio LoRa</summary>
 <div class="aj-body">
 <p class="info" style="color:var(--aviso)">Atencion: todos los nodos de la red deben tener el mismo Spreading Factor y el mismo Token, o dejaran de comunicarse.</p>
 <p class="info">Spreading Factor (6-12):</p>
 <input id="lora-sf" type="number" min="6" max="12" style="width:70px;padding:6px">
 <button class="ajustes-btn" onclick="guardarSF()">Guardar SF</button>
 <p class="info" style="margin-top:8px">Token (clave compartida):</p>
 <input id="lora-token" style="width:50%;padding:6px" placeholder="Token">
 <p class="info" style="margin-top:4px;font-size:.82em">El token guardado se muestra 15 s al abrir Ajustes y luego se oculta. Escribí uno nuevo para cambiarlo.</p>
 <button class="ajustes-btn" onclick="guardarToken()">Guardar token</button>
 <button class="ajustes-btn" onclick="generarToken()">Generar</button>
 <hr style="border-color:var(--accent2);margin:14px 0">
 <p class="info">Saltos maximos del relay / malla (TTL, 1-6):</p>
 <input id="lora-ttl" type="number" min="1" max="6" style="width:70px;padding:6px">
 <button class="ajustes-btn" onclick="guardarTtl()">Guardar saltos</button>
 <p class="info" style="margin-top:6px">Cuantos reenvios en cadena puede dar un mensaje para llegar lejos. 1 = un solo intermediario. Mas saltos = mas alcance, pero mas trafico en el aire. Todos los nodos deberian usar el mismo valor.</p>
 </div></details>
 <details class="aj-sec"><summary>Credenciales del portal</summary>
 <div class="aj-body">
 <p class="info">Usuario:</p>
 <input id="cred-user" maxlength="32" style="width:60%;padding:6px" placeholder="usuario">
 <p class="info" style="margin-top:8px">Nueva clave:</p>
 <input id="cred-pass" type="password" maxlength="32" style="width:60%;padding:6px" placeholder="nueva clave">
 <div style="margin-top:10px">
  <button class="ajustes-btn" style="background:var(--ok)" onclick="guardarCredenciales()">Guardar credenciales</button>
  <button class="ajustes-btn" onclick="ayudaCredenciales()">Ayuda</button>
 </div>
 <p class="info" style="color:var(--aviso);margin-top:6px">Al cambiarlas, el navegador te pedira iniciar sesion de nuevo con las nuevas credenciales.</p>
 <div id="cred-ayuda" style="display:none;margin-top:8px;background:var(--card);border:1px solid var(--accent);border-radius:8px;padding:10px">
  <p class="info"><b>Si olvidaste la clave</b>, hay dos formas de volver a <b>admin / ESP32SNPP</b>:</p>
  <p class="info">1. Manten presionado el boton <b>BOOT</b> del nodo <b>entre 30 y 40 segundos</b> y soltalo (a los 30 s suena un bip de aviso; al soltar, 3 bips confirman el reseteo).</p>
  <p class="info">2. En la raiz (/) de la microSD crea un archivo <b>ResetPass.txt</b> con el contenido <b>1</b>, insertala (o reinicia el nodo). Se restauran las credenciales y el archivo se borra solo.</p>
 </div>
 </div></details>
 <details class="aj-sec"><summary>WiFi</summary>
 <div class="aj-body">
 <div id="wifi-main">
 <p class="info" id="wifi-estado">Cargando...</p>
 <button class="ajustes-btn" onclick="escanearWifi()">Escanear redes</button>
 <div id="wifi-lista" style="margin:8px 0"></div>
 <p class="info">O ingresar manualmente:</p>
 <input id="wifi-ssid-man" style="width:60%;padding:6px" placeholder="SSID">
 <input id="wifi-pass-man" type="password" style="width:60%;padding:6px;margin-top:4px" placeholder="Contraseña">
 <button class="ajustes-btn" onclick="guardarWifiManual()">Conectar</button>
 <div style="margin-top:12px">
 <p class="info" style="margin-top:10px">Redes guardadas (se intentan de arriba a abajo):</p>
 <div id="wifi-lista-guardadas"></div>
  <button class="ajustes-btn" id="btn-forzar-ap" onclick="toggleForzarAP()">Forzar AP</button>
  <button class="ajustes-btn" id="btn-apsta" onclick="toggleApSta()">AP+STA</button>
  <p class="info" style="font-size:.82em;color:var(--info);margin-top:6px"><b>AP:</b> Access Point. Establece un punto de acceso para acceder directamente al portal sin conexion a red.<br><b>AP+STA:</b> Conexion a red y punto de acceso al mismo tiempo. Util si el router aisla los dispositivos. Detalle: el AP usa el mismo canal que el WiFi, ergo, baja la calidad de senal.</p>
 </div>
 </div>
 <div id="wifi-config-panel" style="display:none"></div>
 </div></details>
 <details class="aj-sec"><summary>Fecha y Hora</summary>
 <div class="aj-body">
 <p class="info" id="aj-fechahora">Cargando...</p>
 <p class="info">Zona horaria (offset UTC):</p>
 <input id="aj-tz" type="number" min="-12" max="14" style="width:60px;padding:8px">
 <button class="ajustes-btn" onclick="guardarTz()">Guardar zona</button>
 <p class="info" style="margin-top:12px">Ajustar manualmente:</p>
 <input id="aj-fecha" type="date" style="padding:6px;margin:2px">
 <input id="aj-time" type="time" style="padding:6px;margin:2px">
 <button class="ajustes-btn" onclick="guardarHoraManual()">Setear</button>
 <p style="margin-top:12px"><button class="opcion" onclick="syncNTP()">Sincronizar por internet (NTP)</button></p>
 <hr style="border-color:var(--accent2);margin:10px 0">
 <p class="info"><button class="ajustes-btn" id="ntp-auto-btn" onclick="toggleNtpAuto()">Cargando...</button> Actualizacion automatica cada 24 h</p>
 <p class="info">Si esta activada, el nodo resincroniza la hora por internet cada 24 horas (solo cuando hay una red WiFi conectada).</p>
 </div></details>
 <details class="aj-sec"><summary>Alarma</summary>
 <div class="aj-body">
 <div style="margin:8px 0">
  <button class="ajustes-btn" id="det-btn" onclick="toggleDeteccion()">Cargando...</button>
  <p class="info">Detección Local: lectura de sensores de humo, temperatura y fuego propios.</p>
  <p class="info" style="color:var(--aviso)">Desactive este apartado solo si no instaló ningún sensor contra incendios. La alerta remota (por LoRa) sigue funcionando.</p>
 </div>
 </div></details>
 <details class="aj-sec"><summary>Servicios de notificacion externos</summary>
 <div class="aj-body">
 <div class="dev-head"><span>Notificaciones</span>
  <button class="ajustes-btn" onclick="verAyudaNtfy()">Ayuda</button></div>
  <div id="ntfy-ayuda" style="display:none;background:var(--card);border:1px solid var(--accent);padding:12px;border-radius:8px;margin-top:10px">
  <h4>Como funciona ntfy</h4>
  <p class="info">ntfy es un servicio de notificaciones open source. Funciona con "topicos":</p>
  <p class="info">1. Elegis un nombre de topico (secreto, largo y dificil de adivinar, como una contrasena).</p>
  <p class="info">2. El nodo envia notificaciones a ese topico cuando ocurre un evento (ej. incendio).</p>
  <p class="info">3. Los interesados instalan la app ntfy (gratis, open source) en su celular y se suscriben a ese topico. Reciben la notificacion al instante.</p>
  <h4>HTTP vs HTTPS</h4>
  <p class="info"><b>HTTP</b> (sin cifrado): mas liviano para el nodo, pero el mensaje viaja sin cifrar. Alguien en la red podria leerlo.</p>
  <p class="info"><b>HTTPS</b> (cifrado): el mensaje viaja cifrado y seguro, pero consume mas recursos del nodo.</p>
  <p class="info"><b>Privacidad:</b> en el servidor publico ntfy.sh, cualquiera que sepa el nombre del topico puede ver o enviar notificaciones. Por eso el topico debe ser largo y secreto. Para privacidad total, se puede auto-hospedar ntfy en un servidor propio.</p>
  <h4>Como configurar Telegram</h4>
  <p class="info">1. En Telegram, busca @BotFather y crea un bot con /newbot. Te dara un TOKEN.</p>
  <p class="info">2. Crea un grupo con los interesados y agrega tu bot.</p>
  <p class="info">3. Obtene el Chat ID del grupo (un numero, negativo para grupos).</p>
  <p class="info">4. Pega el token y el chat ID aqui, activa y proba.</p>
  <p class="info">Telegram siempre usa conexion cifrada (HTTPS). Es mas privado que ntfy publico: solo los miembros del grupo reciben los avisos.</p>
 </div>
 <p class="info" style="margin-top:8px"><b>ntfy</b></p>
 <label class="info"><input type="checkbox" id="ntfy-activo"> Activar notificaciones ntfy</label>
 <p class="info" style="margin-top:8px">Servidor (por defecto ntfy.sh):</p>
 <input id="ntfy-servidor" style="width:60%;padding:6px" placeholder="ntfy.sh">
 <p class="info">Topico (nombre secreto, largo):</p>
 <input id="ntfy-topico" style="width:80%;padding:6px" placeholder="ej: alarma-aula-x7k2p9">
 <button class="ajustes-btn" onclick="generarTopico()">Generar aleatorio</button>
 <p class="info" style="margin-top:8px"><label><input type="checkbox" id="ntfy-https"> Cifrado HTTPS</label></p>
 <div style="margin-top:10px">
  <button class="ajustes-btn" onclick="guardarNtfy()">Guardar</button>
  <button class="ajustes-btn" style="background:var(--ok)" onclick="probarNtfy()">Probar notificacion</button>
 </div>
 <br>
 <p class="info" style="margin-top:8px"><b>Telegram</b></p>
 <label class="info"><input type="checkbox" id="tg-activo"> Activar notificaciones Telegram</label>
 <p class="info" style="margin-top:8px">Token del bot:</p>
 <input id="tg-token" style="width:90%;padding:6px" placeholder="123456789:AAH...">
 <p class="info" style="margin-top:4px;font-size:.82em">El token guardado se muestra 15 s al abrir Ajustes y luego se oculta. Escribí uno nuevo para cambiarlo.</p>
 <p class="info">Chat ID (tuyo o del grupo):</p>
 <input id="tg-chatid" style="width:60%;padding:6px" placeholder="-100123456789">
 <div style="margin-top:10px">
  <button class="ajustes-btn" onclick="guardarTg()">Guardar</button>
  <button class="ajustes-btn" style="background:var(--ok)" onclick="probarTg()">Probar notificacion</button>
 </div>
 </div></details>
 <details class="aj-sec"><summary>Pantalla OLED</summary>
 <div class="aj-body">
 <p class="info"><b>Pantalla de bienvenida</b></p>
 <p class="info">Texto que aparece 5 segundos al encender:</p>
 <input id="bienv-txt" maxlength="40" style="width:70%;padding:8px" placeholder="Texto de bienvenida">
 <p class="info"><label><input type="checkbox" id="bienv-activa"> Mostrar pantalla de bienvenida</label></p>
 <div style="margin:8px 0"><label class="info"><input type="checkbox" id="bienv-alt"> Alternar (parpadeo invertido)</label></div>
 <button class="ajustes-btn" onclick="guardarBienvenida()">Guardar bienvenida</button>
 <hr style="border-color:var(--accent2);margin:16px 0">
 <p class="info"><b>Pantalla</b></p>
 <button class="ajustes-btn" onclick="togglePantalla()">Encender/Apagar ahora</button>
 <p class="info" style="margin-top:10px">Contraste dia (1-255):</p>
 <input id="p-cdia" type="number" min="1" max="255" style="width:70px;padding:6px">
 <p class="info">Contraste noche (1-255):</p>
 <input id="p-cnoche" type="number" min="1" max="255" style="width:70px;padding:6px">
 <p class="info">Hora inicio dia / noche:</p>
 <input id="p-hdia" type="number" min="0" max="23" style="width:60px;padding:6px"> /
 <input id="p-hnoche" type="number" min="0" max="23" style="width:60px;padding:6px">
 <p class="info" style="margin-top:8px"><label><input type="checkbox" id="p-apagar"> Apagar en horario</label></p>
 <p class="info">Apagar desde / hasta:</p>
 <input id="p-adesde" type="number" min="0" max="23" style="width:60px;padding:6px"> /
 <input id="p-ahasta" type="number" min="0" max="23" style="width:60px;padding:6px">
 <p class="info" style="margin-top:8px"><label><input type="checkbox" id="p-invertir"> Invertir pantalla</label></p>
 <p class="info">Rotacion:</p>
 <select id="p-rotacion" style="padding:6px"><option value="0">Normal</option><option value="2">180 grados</option></select>
 <br><button class="ajustes-btn" style="margin-top:10px" onclick="guardarPantalla()">Guardar pantalla</button>
 </div></details>
 <details class="aj-sec"><summary>Interfaz</summary>
 <div class="aj-body">
 <p class="info"><b>Colores</b></p>
 <p class="info">Color de la interfaz web de este nodo (se guarda en el nodo).</p>
 <select id="aj-tema" onchange="cambiarTema(this.value)" style="padding:8px;width:100%;max-width:260px;box-sizing:border-box">
  <option value="azul">Azul (por defecto)</option>
  <option value="contraste">Alto contraste</option>
  <option value="verde">Verde</option>
  <option value="ambar">Ambar</option>
  <option value="purpura">Deep purple</option>
  <option value="gris">Gris</option>
 </select>
 <hr style="border-color:var(--accent2);margin:14px 0">
 <p class="info"><b>Pestaña IR</b></p>
 <button class="ajustes-btn" id="irtab-btn" onclick="toggleIrTab()">Cargando...</button>
 <p class="info">Desactive esta pestaña si no dispone de infrarrojo.</p>
 </div></details>
 <details class="aj-sec" ontoggle="if(this.open)comprobarSD()"><summary>Explorador de microSD</summary>
 <div class="aj-body">
 <p class="info">Ver y descargar los archivos de la tarjeta.</p>
 <p class="info" id="sd-estado-aj">Comprobando tarjeta...</p>
 <button class="ajustes-btn" onclick="comprobarSD()">Comprobar tarjeta</button>
 <button class="opcion" id="btn-abrir-sd" onclick="comprobarSD().then(ok=>{ if(ok) window.open('/sd-explorer','_blank'); else alert('No hay microSD insertada.'); })">Abrir explorador de SD</button>
 </div></details>
 <details class="aj-sec"><summary>Sistema</summary>
 <div class="aj-body">
 <button class="opcion" style="background:var(--ok)" onclick="reiniciarNodo()">Reiniciar</button>
 <hr style="border-color:var(--accent2);margin:24px 0">
 <p class="info" style="margin:0 0 4px"><b>Actualizar firmware desde microSD</b></p>
 <p class="info" style="margin:0 0 8px">Copia <code>firmware.bin</code> y <code>firmware.md5</code> (con su suma MD5) a la raiz de la microSD. El <b>MD5 es obligatorio</b>: sin el no se instala. Luego comproba e instala. No cortes la energia durante el proceso.</p>
 <button class="ajustes-btn" style="display:block;margin:0 0 10px" onclick="fwComprobar()">Comprobar firmware en SD</button>
 <button class="ajustes-btn" id="btn-fw-inst" style="display:block;background:var(--danger);margin:0 0 4px" onclick="fwInstalar()" disabled>Instalar actualizacion</button>
 <p id="fw-estado" class="info"></p>
 <hr style="border-color:var(--accent2);margin:24px 0">
 <p class="info" style="margin:0 0 4px"><b>Actualizar firmware desde el portal</b></p>
 <p class="info" style="margin:0 0 8px">Disponible <b>solo por la red propia del nodo (AP)</b>, no por WiFi/router. Primero carga el <code>firmware.md5</code> y despues el <code>firmware.bin</code>; se verifica la suma antes de instalar. No cortes la energia durante el proceso.</p>
 <p class="info" style="margin:0 0 4px">1) Archivo MD5:</p>
 <input type="file" id="fw-md5" accept=".md5,.txt" style="display:block;margin:0 0 6px">
 <button class="ajustes-btn" id="btn-fw-md5" style="display:block;margin:0 0 12px" onclick="fwCargarMd5()">Cargar MD5</button>
 <div id="fw-bin-box" style="display:none">
  <p class="info" style="margin:0 0 4px">2) Archivo firmware.bin:</p>
  <input type="file" id="fw-file" accept=".bin" style="display:block;margin:0 0 10px">
  <button class="ajustes-btn" id="btn-fw-up" style="display:block;background:var(--danger);margin:0 0 4px" onclick="fwSubir()">Subir e instalar</button>
 </div>
 <div id="fw-up-bar" style="display:none;height:10px;background:var(--accent2);border-radius:5px;overflow:hidden;margin:6px 0"><div id="fw-up-fill" style="height:100%;width:0;background:var(--accent)"></div></div>
 <p id="fw-up-estado" class="info"></p>
 <hr style="border-color:var(--accent2);margin:24px 0">
 <button class="opcion" style="background:var(--danger)" onclick="resetTotal()">Resetear TODAS las configuraciones</button>
 <p class="info" style="color:var(--aviso)">Borra toda la configuracion, dispositivos, reglas y deja el sistema de fabrica.</p>
 </div></details>
 <details class="aj-sec"><summary>Acerca de</summary>
 <div class="aj-body">
  <p class="info" style="font-size:1.2em;color:var(--accent);margin-bottom:0"><b>Wali Link</b></p>
  <p class="info" style="margin-top:2px">Sistema de automatizacion y alarma para nodos ESP32 + LoRa.</p>
  <p class="info" style="margin-top:12px"><b>Declaracion legal</b></p>
  <p class="info">Este firmware es un proyecto educativo de automatizacion desarrollado con fines de aprendizaje. Se entrega "tal cual", sin garantia de ningun tipo. No esta certificado como equipo de deteccion de incendios ni sustituye a los sistemas de alarma homologados: no debe usarse como unico medio de proteccion de personas o bienes. El autor y la institucion no se responsabilizan por da&ntilde;os o perjuicios derivados de su uso. El autor no se hace responsable por filtraciones de datos personales provocadas por terceros, ni por da&ntilde;os a dispositivos ajenos al ecosistema de los nodos, ni de una eventual guerra termonuclear, ni de que repruebes tu examen por no estudiar lo suficiente.</p>
  <p class="info" style="margin-top:12px"><b>Licencia</b></p>
  <p class="info">Wali Link es software libre: podes redistribuirlo y/o modificarlo bajo los terminos de la Licencia Publica General de GNU (GNU GPL) version 3, publicada por la Free Software Foundation. Se distribuye con la esperanza de que sea util, pero SIN NINGUNA GARANTIA. El texto completo esta en https://www.gnu.org/licenses/gpl-3.0.html</p>

  <p class="info" style="margin-top:12px"><b>Politica de privacidad</b></p>
  <p class="info">Wali Link funciona de forma local en el nodo. El proyecto no tiene servidores propios ni recopila o envia datos a sus autores: no hay telemetria.</p>
  <p class="info" style="margin-top:4px"><b>Se guarda en el nodo</b> (microSD y memoria interna): la configuracion (incluidas las credenciales WiFi y los tokens de LoRa y de notificaciones), las reglas, los dispositivos IR y los registros de eventos. Todo queda en tu nodo; protegelo cuidando el acceso fisico y la microSD.</p>
  <p class="info" style="margin-top:4px"><b>Sale del nodo solo si lo configuras:</b> las notificaciones a Telegram y ntfy (el texto del aviso viaja a esos servicios de terceros, sujetos a sus propias politicas de privacidad) y la consulta de hora por NTP. Los mensajes LoRa viajan por radio entre nodos sin cifrado; no envies datos sensibles por esa via.</p>
  <p class="info" style="margin-top:4px"><b>Seguridad:</b> el portal exige usuario y clave, bloquea una IP tras varios intentos fallidos y no conserva los tokens en el navegador salvo un breve revelado al abrir Ajustes. La actualizacion de firmware por el portal solo se admite por la red propia del nodo (AP) y con verificacion MD5. Cambia las credenciales de fabrica.</p>
  <p class="info" style="margin-top:4px"><b>Proteccion de datos:</b> si el sistema se despliega en una institucion y llegara a registrar datos de personas, quien lo opera es el responsable del tratamiento y debe cumplir la normativa local de proteccion de datos personales (en Paraguay, la legislacion vigente en la materia) e informar a los afectados cuando corresponda. Por defecto, Wali Link no recopila datos personales de terceros.</p>
  <p class="info" style="margin-top:4px"><b>Contacto:</b> para consultas de privacidad o para reportar un problema, abri un issue en el repositorio del proyecto (GitHub o GitLab; ver la seccion Autor). Mas adelante puede habilitarse un correo dedicado.</p>

  <p class="info" style="margin-top:12px"><b>Librerias de terceros y sus licencias</b></p>
  <p class="info">Wali Link se publica bajo GPLv3 e incorpora librerias de codigo abierto, cada una bajo su propia licencia:</p>
  <p class="info" style="margin-top:4px">
   - Arduino core para ESP32 (Espressif) &mdash; LGPL-2.1 / Apache-2.0<br>
   - ESPAsyncWebServer y AsyncTCP &mdash; LGPL-3.0<br>
   - IRremoteESP8266 &mdash; LGPL-2.1<br>
   - U8g2 (olikraus) &mdash; BSD-2-Clause<br>
   - arduino-LoRa (sandeepmistry) &mdash; MIT<br>
   - RTClib (Adafruit) &mdash; MIT<br>
   - DallasTemperature &mdash; LGPL-2.1<br>
   - OneWire &mdash; licencia permisiva (tipo MIT)
  </p>
  <p class="info" style="margin-top:4px">Las marcas y nombres de terceros (Telegram, ntfy, etc.) pertenecen a sus respectivos duenos; su mencion no implica afiliacion. "Wall-E" es marca de Disney/Pixar: el nombre Wali Link solo hace un guino y no tiene relacion con ellos.</p>
  <p class="info" style="margin-top:4px"><b>Uso de radio:</b> el modulo LoRa opera en 433 MHz (banda ISM). Su uso debe respetar la normativa local de radiocomunicaciones (en Paraguay, la CONATEL), incluidos los limites de potencia y de ciclo de trabajo.</p>

  <p class="info" style="margin-top:12px"><b>Autor</b></p>
  <p class="info">Jamil Messelmani Gomez.</p>
  <p class="info" style="margin-top:4px">
   GitHub: <a href="https://github.com/JamilMGomez/" target="_blank" rel="noopener" style="color:var(--accent)">github.com/JamilMGomez</a><br>
   GitLab: <a href="https://gitlab.com/JamilGomez" target="_blank" rel="noopener" style="color:var(--accent)">gitlab.com/JamilGomez</a>
  </p>

  <p class="info" style="margin-top:12px"><b>Agradecimientos</b></p>
  <p class="info">
  - Ing. Marcelo Velázquez<br>
  - Ing. Gaspar Rodríguez<br>
  - Ing. Vicente Monges<br>
  - Lic. Msc. Fátima Meza Varela<br>
  - Roberto Vega
  </p>

  <p class="info" style="margin-top:16px;color:var(--info)">Proyectado para el Servicio Nacional de Promocion Profesional (SNPP) de Hernandarias, Paraguay por el curso Tecnico Superior en Mecatronica Industrial promo 2026.</p>
 </div></details>
</div>


<div class="panel">
 <h3>Estado del sistema</h3>
 <p class="info" id="sys-uso" style="margin:4px 0 10px">Uso del sistema: abriendo pestaña...</p>
 <h3 style="margin:14px 0 6px">Registro</h3>
 <div style="display:flex;justify-content:space-between;align-items:center;gap:6px;margin:8px 0;flex-wrap:wrap">
  <button class="ajustes-btn" id="log-toggle-btn" onclick="toggleLog()">Cargando...</button>
  <button class="ajustes-btn" id="debug-toggle-btn" onclick="toggleDebug()">Cargando...</button>
  <button class="ajustes-btn" style="background:var(--ok)" onclick="descargarLog()">Descargar</button>
 </div>
 <p class="info" style="font-size:.82em">El "Monitor serie" controla si el nodo envia mensajes por USB al monitor de la IDE (modo debug). Apagarlo no afecta este registro.</p>
 <p class="info" id="log-info"></p>
 <pre id="log-caja" style="background:var(--card);color:var(--info);padding:10px;height:280px;overflow-y:scroll;font-size:.72em;white-space:pre-wrap;border:1px solid var(--accent);border-radius:8px">Cargando...</pre>
 <button class="opcion" onclick="cargarLog()">Actualizar</button>
 <hr style="border-color:var(--accent2);margin:18px 0">
 <h3 style="margin:0 0 6px">Diagrama</h3>
 <p class="info">Estado y conexiones de cada pin del nodo (segun la configuracion actual).</p>
 <div id="diag-board" class="diag-board"></div>
 <div class="diag-legend">
  <span><i class="dg-dot on"></i>Activo / ON</span>
  <span><i class="dg-dot off"></i>Inactivo / OFF</span>
  <span><i class="dg-dot det"></i>Alarma</span>
  <span><i class="dg-dot aut"></i>Libre (Automatismo)</span>
  <span><i class="dg-dot ir"></i>IR</span>
  <span><i class="dg-dot bus"></i>Bus en uso</span>
 </div>
 <button class="opcion" style="margin-top:10px" onclick="cargarDiagrama()">Actualizar diagrama</button>
 <button class="opcion" id="btn-envivo" style="margin-top:10px" onclick="toggleEnVivo()">Señales en vivo: OFF</button>
 <div id="diag-vivo" style="margin-top:10px"></div>
 <details class="aj-sec" style="margin-top:18px"><summary>Info de sensores y conexiones</summary>
 <div class="aj-body">
  <p class="info">
  - Sensor de humo/gas MQ-2: salida analogica (AO) a GPIO36 (ADC, solo entrada).<br>
  - Sensor de llama: salida digital (DO) a GPIO35 (solo entrada).<br>
  - Sensor de temperatura Dallas DS18B20: linea de datos a GPIO4 (bus 1-Wire).<br>
  - Rele de accionadores: GPIO12.<br>
  - Buzzer de alarma: GPIO13 (comparte linea con el CS de la microSD).<br>
  - Emisor infrarrojo (IR TX): GPIO25. Receptor infrarrojo (IR RX): GPIO34 (solo entrada).<br>
  - Pulsador BOOT: GPIO0 (pulsacion corta: reset de alarma; 3-10 s: activar AP+STA; 13-20 s: forzar modo AP; 30-40 s: recuperar credenciales).<br>
  - Pantalla OLED y reloj RTC: bus I2C, SDA=GPIO21, SCL=GPIO22.<br>
  - Radio LoRa SX1278 (433 MHz): SCK=5, MISO=19, MOSI=27, CS=18, RST=23, DIO0=26.<br>
  - microSD: SCK=14, MISO=2, MOSI=15, CS=13.
  </p>

  <p class="info" style="margin-top:12px"><b>Esquema del sensor de humo MQ-2</b></p>
  <pre style="overflow-x:auto;background:var(--card);padding:8px;border-radius:8px;font-size:12px;line-height:1.35">   MQ-2 (modulo)          ESP32
  +-----------+
  |    VCC    |---------- 5V
  |    GND    |---------- GND
  |    AO     |--[divisor]--- GPIO36  (ADC - humo)
  |    DO     |---------- (sin usar)
  +-----------+
  Nota: la AO puede entregar hasta ~5V; use un divisor
  resistivo para no superar 3.3V en la entrada del ADC.</pre>

  <p class="info" style="margin-top:12px"><b>Esquema del sensor de temperatura DS18B20</b></p>
  <pre style="overflow-x:auto;background:var(--card);padding:8px;border-radius:8px;font-size:12px;line-height:1.35">   DS18B20              ESP32
  +----------+
  |   VDD    |---------- 3V3 ----+
  |   DATA   |---------- GPIO4 --+--[ 4.7k ]--- 3V3
  |   GND    |---------- GND
  +----------+
  El bus 1-Wire es de colector abierto: la resistencia de
  4.7k entre DATA y 3V3 mantiene la linea en alto para que
  el sensor pueda comunicarse llevandola a bajo.</pre>

  <p class="info" style="margin-top:12px"><b>Entradas NA / NC y resistencias pull-up</b></p>
  <p class="info">Las reglas de automatismo del tipo "Senal en un pin" leen contactos secos normalmente abiertos (NA) o normalmente cerrados (NC). El contacto se cablea entre el pin y GND: con pull-up, el pin queda en ALTO en reposo y pasa a BAJO cuando el contacto conduce.</p>
  <p class="info">Los pines de solo entrada GPIO34, 35, 36 y 39 NO tienen resistencias internas, por lo que un contacto NA/NC en ellos necesita una pull-up externa; valor recomendado 10 kohm a 3.3V, suficiente para fijar un ALTO estable sin consumir corriente apreciable. En los demas GPIO puede habilitarse la pull-up interna del ESP32 por software. Caso aparte: el DATA del DS18B20 (GPIO4) requiere 4.7 kohm por protocolo (ver esquema), no 10 kohm.</p>
 </div></details>
</div>

<p id="fw-footer" class="info" style="text-align:center;color:var(--muted);font-size:.82em;padding:14px 16px 20px">Desarrollado por Jamil Messelmani Gomez</p>

<script>
 // Escape para HTML (texto y atributos): neutraliza XSS en innerHTML
 const esc=s=>String(s==null?'':s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;').replace(/'/g,'&#39;');
 // Escape para argumentos de cadena dentro de onclick="fn('...')": primero JS, luego HTML del delimitador de atributo
 const escJ=s=>String(s==null?'':s).replace(/\\/g,'\\\\').replace(/'/g,"\\'").replace(/&/g,'&amp;').replace(/"/g,'&quot;').replace(/</g,'&lt;').replace(/>/g,'&gt;');
 const paneles=document.querySelectorAll('.panel');
 const tabsb=document.querySelectorAll('.tabs button');
 function verTab(i,b){pararDiagVivo();paneles.forEach(p=>p.classList.remove('activo'));tabsb.forEach(x=>x.classList.remove('activo'));paneles[i].classList.add('activo');b.classList.add('activo'); if(i===1){ cargarAlarma(); iniciarRefrescoAlarma(); } if(i===2){ cargarReglas(); } if(i===3){ cargarComunicacion(); cargarComandos(); iniciarRefrescoCom(); } if(i===4){ cargarAjustes(); } if(i===5){ cargarSistemaUso(); cargarLog(); cargarDiagrama(); } } const irHome=document.getElementById('ir-home'),irList=document.getElementById('ir-list'),irDev=document.getElementById('ir-dev');
 const irDevAdd=document.getElementById('ir-dev-add');
 const irMap=document.getElementById('ir-map');
 const irAjustes=document.getElementById('ir-ajustes');
 const irImport=document.getElementById('ir-import');
 const irAyuda=document.getElementById('ir-ayuda');
 const irAires=document.getElementById('ir-aires');
 function irShow(el){[irHome,irList,irDev,irDevAdd,irMap,irAjustes,irImport,irAyuda,irAires].forEach(e=>e.style.display='none');el.style.display='block';}
 function modoRecepcion(btn){
  const r=document.getElementById('recepcion');
  const abierto = (r.style.display!=='none' && r.style.display!=='');
  if(abierto){   // segundo toque: cerrar y esconder los botones
   r.style.display='none';
   if(btn){ btn.style.background=''; btn.textContent='Buscar por recepcion IR'; }
  } else {
   r.style.display='block';
   if(btn){ btn.style.background='var(--ok)'; btn.textContent='Recepcion IR (abierto)'; }
  }
 }
 function irInicio(){irShow(irHome);}
 const ELECTRA=['Power','Temp +','Temp -','Modo','Ventilador','Swing V','Swing H','Turbo','Quiet','Clean','Luz'];

 // ===== ALARMA (Bloque 2a: interruptor de activacion) =====
 let holdRefresco=false;
 let timerAlarma=null;
 async function cargarAlarma(){
  try{
   const d=await (await fetch('/api/alarma-estado')).json();
   const est=document.getElementById('alarma-estado');
   const btn=document.getElementById('btn-alarma');
   const nota=document.getElementById('alarma-nota');
   const sens=document.getElementById('alarma-sensores');
   if(d.activa){
    btn.textContent='Desactivar alarma'; btn.style.background='var(--danger)';
    // Alerta(s) de incendio informada(s) por OTRO(S) nodo(s) via LoRa
    const listaAl = (d.alertas && d.alertas.length) ? d.alertas.join(', ') : '';
    const remoto = (d.alerta_remota && listaAl) ? '<div style="color:#fff;background:var(--danger);padding:6px 10px;border-radius:8px;margin:6px 0;font-weight:700">🔥 Incendio reportado por: '+listaAl+' (por LoRa)</div>' : '';
    // Sensores en vivo: solo si la deteccion local esta activa
    sens.style.display = d.deteccion ? 'block' : 'none';
    // Con deteccion local OFF el bloque de sensores (que trae el boton Silenciar) se
    // oculta, asi que mostramos un boton de silenciar/resetear aparte para ese caso.
    document.getElementById('alarma-acc-off').style.display = d.deteccion ? 'none' : 'block';
    // Sincroniza el silenciado temporizado con el estado del nodo (reload / otro dispositivo).
    // Re-alinea si la diferencia supera ~90s: refleja cambios hechos por el nodo u otra pestana.
    if(d.snooze_min>0){ const se=Date.now()+d.snooze_min*60000; if(Math.abs(se-snoozeEnd)>90000){ snoozeEnd=se; snoozeSet = d.snooze_min>30?60:(d.snooze_min>15?30:15); } }
    else { snoozeEnd=0; snoozeSet=0; }
    pintarSnooze();
    if(d.deteccion){
     nota.innerHTML = remoto;
    } else {
     nota.innerHTML = remoto || '<span style="color:var(--aviso)">Deteccion local desactivada. Solo alerta remota activa.</span>';
    }
    // estado grande: incendio local > incendio remoto > prealarma > vigilando
    if(d.estado==='alarma'){ est.textContent='** INCENDIO **'; est.className='estado-grande est-off'; }
    else if(d.alerta_remota){ est.textContent='** INCENDIO remoto **'; est.className='estado-grande est-off'; }
    else if(d.estado==='prealarma'){ est.textContent='Pre-alarma'; est.className='estado-grande'; est.style.background='var(--warn)'; est.style.color='#000'; }
    else { est.textContent='Vigilando'; est.className='estado-grande est-on'; }
    if(d.deteccion){
     if(!d.humo_activo) document.getElementById('sens-humo').textContent='Humo: OFF';
     else if(d.humo_salto_on) document.getElementById('sens-humo').textContent='Humo: '+d.humo+' (salto '+d.humo_salto+')';
     else document.getElementById('sens-humo').textContent='Humo: '+d.humo;
     document.getElementById('sens-llama').textContent='Llama: '+(d.llama?'DETECTA':'no');
     document.getElementById('sens-temp').textContent='Temp: '+d.temp+' C';
     document.getElementById('sens-est').textContent='Estado: '+d.estado+(d.enclavada?' (enclavada)':'');
     document.getElementById('sens-temp').textContent='Temp: '+(d.temp_desc?'DESCONECTADO':d.temp+' C');
     // Solo sincronizar los campos de recalibracion con la seccion CERRADA,
     // para no pisar lo que el usuario escribe mientras la tiene abierta.
     const rs=document.getElementById('recal-sec');
     if(rs && !rs.open){
      setCal('cal-humo-pre',d.humo_pre); setCal('cal-humo-alarm',d.humo_alarm);
      setCal('cal-temp-pre',d.temp_pre); setCal('cal-temp-alarm',d.temp_alarm);
      setCal('cal-salto-pre',d.humo_salto_pre); setCal('cal-salto-alarm',d.humo_salto_alarm); setCal('cal-salto-seg',d.humo_salto_seg);
      calFijoOn=d.humo_fijo_on; calSaltoOn=d.humo_salto_on;
      renderCalBtn('cal-fijo-btn',calFijoOn); renderCalBtn('cal-salto-btn',calSaltoOn);
     }
    }
    } else {
    est.textContent='Alarma: DESACTIVADA'; est.className='estado-grande est-off';
    btn.textContent='Activar alarma'; btn.style.background='var(--ok)';
    nota.innerHTML='<b style="color:var(--hi)">Atencion: la proteccion contra incendios esta apagada.</b>';
    sens.style.display='none';
    document.getElementById('alarma-acc-off').style.display='none';
   }
   // Historial de detecciones (solo si hubo alguna)
   const hc=document.getElementById('hist-alarma');
   if(hc){
    if(d.hist && d.hist.length){
     let h='<b class="info">Historial de alarmas (ultimas '+d.hist.length+')</b>';
     h+='<table style="width:100%;border-collapse:collapse;margin-top:6px;font-size:.82em">';
     d.hist.forEach(function(e){
      h+='<tr><td style="padding:3px 6px;border-bottom:1px solid var(--accent2);white-space:nowrap">'+e.ts+'</td>'
        +'<td style="padding:3px 6px;border-bottom:1px solid var(--accent2)">'+esc(e.razon)+'</td></tr>';
     });
     h+='</table>';
     hc.innerHTML=h; hc.style.display='block';
    } else { hc.innerHTML=''; hc.style.display='none'; }
   }
  }catch(e){ document.getElementById('alarma-estado').textContent='Error: '+e; }
 }
 // No pisar el campo mientras el usuario lo edita
 function setCal(id,v){ const el=document.getElementById(id); if(el && document.activeElement!==el) el.value=v; }
 // Estado ON/OFF de los dos modos de humo (se guardan al pulsar "Guardar Valores")
 let calFijoOn=true, calSaltoOn=false;
 function renderCalBtn(id,on){ const b=document.getElementById(id); if(!b) return; b.textContent=on?'ON':'OFF'; b.style.background=on?'var(--ok)':'var(--danger)'; }
 function toggleCalFijo(){ calFijoOn=!calFijoOn; renderCalBtn('cal-fijo-btn',calFijoOn); }
 function toggleCalSalto(){ calSaltoOn=!calSaltoOn; renderCalBtn('cal-salto-btn',calSaltoOn); }
 async function guardarUmbrales(){
  const hp=parseInt(document.getElementById('cal-humo-pre').value);
  const ha=parseInt(document.getElementById('cal-humo-alarm').value);
  const tp=parseFloat(document.getElementById('cal-temp-pre').value);
  const ta=parseFloat(document.getElementById('cal-temp-alarm').value);
  const sp=parseInt(document.getElementById('cal-salto-pre').value);
  const sa=parseInt(document.getElementById('cal-salto-alarm').value);
  const ss=parseInt(document.getElementById('cal-salto-seg').value);
  if([hp,ha,sp,sa,ss].some(isNaN)||[tp,ta].some(isNaN)){ alert('Complete todos los valores'); return; }
  if(hp>=ha){ alert('Humo (fijo): la pre-alarma debe ser menor que la alarma total'); return; }
  if(sp>=sa){ alert('Humo (salto): el salto de pre-alarma debe ser menor que el de alarma total'); return; }
  if(ss<1||ss>120){ alert('El tiempo del salto debe estar entre 1 y 120 segundos'); return; }
  if(tp>=ta){ alert('La pre-alarma de temperatura debe ser menor que la alarma total'); return; }
  const q='/api/set-umbrales?hp='+hp+'&ha='+ha+'&tp='+tp+'&ta='+ta+'&fijo='+(calFijoOn?1:0)+'&salto='+(calSaltoOn?1:0)+'&sp='+sp+'&sa='+sa+'&ss='+ss;
  const r=await (await fetch(q)).json();
  if(r.ok){ alert('Umbrales guardados'); cargarAlarma(); } else alert('No se pudo: '+(r.msg||''));
 }
 async function toggleAlarma(){
  const r=await (await fetch('/api/toggle-alarma')).json();
  if(r.ok) cargarAlarma(); else alert('No se pudo cambiar');
 }
 async function alarmaReset(){ await fetch('/api/alarma-reset'); cargarAlarma(); }
 async function alarmaPrueba(){
  const r=await (await fetch('/api/alarma-prueba')).json();
  if(!r.ok) alert('No se pudo: '+(r.msg||''));
 }
 function toggleHold(){
  holdRefresco=!holdRefresco;
  document.getElementById('btn-hold').textContent = holdRefresco?'Reanudar':'Hold';
  document.getElementById('btn-hold').style.background = holdRefresco?'var(--danger)':'var(--accent2)';
 }
 // Refresco automatico cada 3s cuando la pestana Alarma esta activa
 function iniciarRefrescoAlarma(){
  if(timerAlarma) return;
  timerAlarma=setInterval(()=>{
   const panelAlarma=paneles[1];
   if(panelAlarma.classList.contains('activo') && !holdRefresco) cargarAlarma();
  },3000);
 }

 // Silenciado temporizado: un solo boton que cicla 0->15->30->60->0 min con cuenta atras.
 let snoozeEnd=0;  // timestamp ms de fin del silenciado (0 = inactivo)
 let snoozeSet=0;  // minutos comandados (0/15/30/60): el ciclo avanza por toques, no por tiempo restante
 function pintarSnooze(){
  const b=document.getElementById('btn-snooze'); if(!b) return;
  const rem=snoozeEnd-Date.now();
  if(rem>0){ b.textContent='Silenciado: '+Math.ceil(rem/60000)+' min'; b.style.background='var(--warn)'; b.style.color='#000'; b.style.border='2px solid var(--hi)'; }
  else { snoozeEnd=0; snoozeSet=0; b.textContent='Silenciado temporizado'; b.style.background='var(--accent2)'; b.style.color='#fff'; b.style.border='none'; }
 }
 setInterval(pintarSnooze,1000);
 async function snoozeCiclo(){
  const min = snoozeSet===0?15 : snoozeSet===15?30 : snoozeSet===30?60 : 0;   // siguiente paso del ciclo (por toques)
  const r=await (await fetch('/api/alarma-snooze?min='+min)).json();
  if(!r.ok){ alert('No se pudo: '+(r.msg||'')); return; }
  snoozeSet=min;
  snoozeEnd = min?Date.now()+min*60000:0;
  pintarSnooze();
 }

 let timerCom=null;
 function iniciarRefrescoCom(){
  if(timerCom) return;
  timerCom=setInterval(()=>{
   const panelCom=paneles[3];
   if(panelCom.classList.contains('activo')) cargarComunicacion();
  },3000);
 }

 async function cargarComunicacion(){
  try{
   const d=await (await fetch('/api/com-eventos')).json();
   const chat=document.getElementById('com-chat');
   const evs=document.getElementById('com-eventos-lista');
   // ¿El usuario esta mirando el final? Solo entonces auto-bajamos tras refrescar,
   // para no interrumpir la lectura del historial cuando scrollea hacia arriba.
   const pegadoAbajo = (chat.scrollHeight - chat.scrollTop - chat.clientHeight) < 40;
   let htmlChat='', htmlEv='';
   // d viene del mas nuevo al mas viejo; para el chat lo invertimos (viejo arriba, nuevo abajo)
   const arr=d.slice().reverse();
   const esc=s=>String(s==null?'':s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;');
   arr.forEach(e=>{
    if(e.tipo==='msg' || e.tipo==='msg_env'){
     // Chat: enviados a la derecha, recibidos a la izquierda
     const enviado = e.tipo==='msg_env';
     const align = enviado?'right':'left';
     // Color: verde enviado / acento recibido. Naranja si el enviado no se confirmo (est==3).
     let color = enviado?'var(--ok)':'var(--accent)';
     if(enviado && e.est===3) color='var(--warn)';
     // Pie: recibidos -> "-72dBm, SNR 9.5, 20:05" ; enviados -> hora (+ aviso si naranja)
     let pie = '';
     if(e.sig) pie = e.rssi+'dBm, SNR '+e.snr+', '+(e.hora||'');
     else { pie = (e.hora||''); if(enviado && e.est===3) pie += ' · sin confirmar'; }
     const encab = e.encab ? '<div style="font-size:.72em;opacity:.8;margin-bottom:2px">'+esc(e.encab)+'</div>' : '';
     htmlChat+='<div style="text-align:'+align+';margin:5px 0">'+
       '<span style="display:inline-block;background:'+color+';color:#fff;padding:6px 10px;border-radius:10px;max-width:80%;text-align:left;overflow-wrap:anywhere;word-break:break-word">'+
         encab+
         '<div style="font-size:.9em;line-height:1.25">'+esc(e.texto)+'</div>'+
         '<div style="font-size:.72em;opacity:.75;margin-top:3px">'+esc(pie)+'</div>'+
       '</span></div>';
    }
   });
   // Eventos (emergencias, estados) - del mas nuevo primero
   d.forEach(e=>{
    if(e.tipo==='emergencia' || e.tipo==='estado'){
     let color=e.tipo==='emergencia'?'var(--hi)':'var(--ok)';
     let pref=e.tipo==='emergencia'?'🔥 ':'ℹ ';
     htmlEv+='<div style="color:'+color+';padding:2px 0;border-bottom:1px solid var(--accent)">'+pref+esc(e.texto)+'</div>';
    }
   });
   chat.innerHTML = htmlChat || '<span style="color:var(--muted)">Sin mensajes</span>';
   evs.innerHTML = htmlEv || '<span style="color:var(--muted)">Sin eventos</span>';
   if(pegadoAbajo) chat.scrollTop=chat.scrollHeight;   // solo si estaba al final
   // NO llamamos cargarComandos() aca: leeria la SD cada 3s (spike del buzzer en GPIO13).
   // La lista de comandos se carga al abrir la pestana y al agregar/borrar uno.
  }catch(e){ /* silencioso */ }
 }
 async function borrarChat(){
  if(!confirm('¿Borrar todo el historial de mensajes del chat? Esta accion no se puede deshacer.')) return;
  try{
   const r=await (await fetch('/api/com-borrar')).json();
   if(r.ok){ setTimeout(cargarComunicacion, 250); } else alert('No se pudo borrar el chat');
  }catch(e){ alert('Error al borrar: '+e); }
 }
 async function comEnviarMsg(){
  const t=document.getElementById('com-txt').value.trim();
  if(!t){ alert('Escribí un mensaje'); return; }
  const sel=document.getElementById('cmd-dest');
  const dest=sel?sel.value:'';
  if(!dest){ alert('Elegí un nodo destino'); return; }
  // Bloquear interfaz
  const txtArea=document.getElementById('com-txt');
  const btnEnviar=document.querySelector('[onclick="comEnviarMsg()"]');
  txtArea.disabled=true; if(btnEnviar){ btnEnviar.disabled=true; btnEnviar.textContent='Enviando...'; }

  const r=await (await fetch('/api/com-enviar-msg?txt='+encodeURIComponent(t)+'&dest='+encodeURIComponent(dest))).json();
  if(!r.ok){
   desbloquearMsg(); alert('No se pudo enviar: '+(r.msg||''));
   return;
  }
  // El loop crea la burbuja ~20ms despues de encolar: refrescamos con leve demora
  txtArea.value=''; setTimeout(cargarComunicacion, 250);
  if(btnEnviar) btnEnviar.textContent='Aguardando confirmacion...';

  // Polling del ACK
  let intentos=0;
  const timer=setInterval(async ()=>{
   intentos++;
   const a=await (await fetch('/api/ack-estado')).json();
   if(a.estado==='confirmado'){
    clearInterval(timer); desbloquearMsg(); cargarComunicacion();   // burbuja a verde
   } else if(a.estado==='timeout' || intentos>12){
    clearInterval(timer); desbloquearMsg(); cargarComunicacion();   // burbuja a naranja
    alert('El destinatario no recibió el mensaje (sin confirmación).');
   }
  }, 500);
 }
 function desbloquearMsg(){
  const txtArea=document.getElementById('com-txt');
  const btnEnviar=document.querySelector('[onclick="comEnviarMsg()"]');
  txtArea.disabled=false;
  if(btnEnviar){ btnEnviar.disabled=false; btnEnviar.textContent='Enviar mensaje'; }
 }
 async function comCmd(cmd,arg){
  const sel=document.getElementById('cmd-dest');
  const dest=sel?sel.value:'';
  if(!dest){ alert('Elegí un nodo destino'); return; }
  const r=await (await fetch('/api/com-enviar-cmd?cmd='+encodeURIComponent(cmd)+'&arg='+encodeURIComponent(arg)+'&dest='+encodeURIComponent(dest))).json();
  if(r.ok) alert('Comando "'+cmd+'" enviado a '+dest); else alert('No se pudo: '+(r.msg||''));
 }

 async function cargarComandos(){
  try{
   const d=await (await fetch('/api/comandos')).json();
   // Selector de destino
   const sel=document.getElementById('cmd-dest');
   sel.innerHTML='';
   if(!d.peers.length){ sel.innerHTML='<option value="">(sin nodos)</option>'; }
   else d.peers.forEach(p=>sel.innerHTML+='<option value="'+esc(p)+'">'+esc(p)+'</option>');
   // Lista de comandos personalizados
   const c=document.getElementById('cmd-personalizados');
   if(!d.comandos.length){ c.innerHTML='<p class="info" style="color:var(--muted)">No hay comandos personalizados</p>'; return; }
   c.innerHTML='';
   const grid=document.createElement('div'); grid.className='opciones-grid';
   d.comandos.forEach(cmd=>{
    const wrap=document.createElement('div'); wrap.style.cssText='display:flex;gap:4px;align-items:center;margin:6px 0';
    wrap.innerHTML='<button class="opcion" style="margin:0;flex:1" onclick="enviarComando(\''+cmd+'\')">'+cmd+'</button>'+
     '<button class="ajustes-btn" style="background:var(--danger)" onclick="eliminarComando(\''+cmd+'\')">X</button>';
    c.appendChild(wrap);
   });
  }catch(e){ /* silencioso */ }
 }
 async function agregarComando(){
  const n=prompt('Nombre del comando (ej: LUZ_AULA):');
  if(!n||!n.trim()) return;
  const r=await (await fetch('/api/comando-add?nombre='+encodeURIComponent(n.trim()))).json();
  if(r.ok) cargarComandos(); else alert('No se pudo: '+(r.msg||''));
 }
 async function enviarComando(nombre){
  const dest=document.getElementById('cmd-dest').value;
  if(!dest){ alert('No hay nodo destino'); return; }
  const r=await (await fetch('/api/comando-enviar?nombre='+encodeURIComponent(nombre)+'&dest='+encodeURIComponent(dest))).json();
  if(r.ok) alert('Comando "'+nombre+'" enviado a '+dest); else alert('No se pudo: '+(r.msg||''));
 }
 async function eliminarComando(nombre){
  if(!confirm('Eliminar el comando "'+nombre+'"?')) return;
  const r=await (await fetch('/api/comando-del?nombre='+encodeURIComponent(nombre))).json();
  if(r.ok) cargarComandos();
 }

 async function verDispositivos(){
  irShow(irList);
  const c=document.getElementById('lista-disp'); c.innerHTML='Cargando...';
  try{
   const d=await (await fetch('/api/devices')).json();
   if(!d.length){c.innerHTML='<p class="vacio">No hay dispositivos</p>';}
   else{ c.innerHTML='';
    d.forEach(v=>{const b=document.createElement('button');b.className='item-disp';
     b.textContent=v.nombre+'  ('+v.tipo+')';b.onclick=()=>verDispositivo(v.id);c.appendChild(b);});
   }
  }catch(e){c.innerHTML='Error: '+e;}
  const sep=document.getElementById('sep-incompletos');
  const ci=document.getElementById('lista-incompletos');
  try{
   const inc=await (await fetch('/api/devices-incompletos')).json();
   if(inc.length){ sep.style.display='block'; ci.innerHTML='';
    inc.forEach(v=>{const b=document.createElement('button');b.className='item-disp';
     b.style.borderColor='var(--aviso)';
     b.textContent=v.nombre+'  ('+v.botones+' botones, incompleto)';
     b.onclick=()=>tocarIncompleto(v.id,v.nombre,v.botones);ci.appendChild(b);});
   } else sep.style.display='none';
  }catch(e){ sep.style.display='none'; }
 }
 function verImportar(){ irShow(irImport); document.getElementById('import-info').textContent=''; }
 function bajarScriptIR(os){
  // El .py es la herramienta (cross-platform); el lanzador (.bat/.sh) es lo que se
  // arrastra o ejecuta. Se descargan los dos para el SO elegido.
  const bajar=(url,nombre)=>{ const a=document.createElement('a'); a.href=url; a.download=nombre; document.body.appendChild(a); a.click(); a.remove(); };
  bajar('/ir-script/py','convertir_ir.py');
  if(os==='win') setTimeout(()=>bajar('/ir-script/bat','convertir_ir.bat'),500);
  else           setTimeout(()=>bajar('/ir-script/sh','convertir_ir.sh'),500);
 }
 async function hacerImport(){
  const txt=document.getElementById('import-txt').value;
  if(!txt.trim()){ alert('Pega el texto del dispositivo'); return; }
  const info=document.getElementById('import-info');
  info.textContent='Importando...';
  try{
   const res=await fetch('/api/importar',{method:'POST',body:txt});
   const d=await res.json();
   if(d.ok){
    let m='Importado: '+d.validos+' botones';
    if(d.descartados>0) m+=' ('+d.descartados+' descartados: '+d.descartadosNombres+')';
    info.innerHTML='<span style="color:var(--ok)">'+m+'</span><br>Disponible en Dispositivos registrados.';
   } else info.innerHTML='<span style="color:var(--hi)">Error: '+d.msg+'</span>';
  }catch(e){ info.textContent='Error de red: '+e; }
 }
 let devActual=null;
 async function verDispositivo(id){
  devActual=id;
  irShow(irDev);
  const d=await (await fetch('/api/device?id='+encodeURIComponent(id))).json();
  if(d.error){document.getElementById('dev-nombre').textContent='Error';return;}
  document.getElementById('dev-nombre').textContent=d.nombre;
  const info=document.getElementById('dev-info'),g=document.getElementById('dev-grid');
  g.style.gridTemplateColumns='repeat('+d.columnas+',1fr)'; g.innerHTML='';
  let nombres=[];
  if(d.tipo==='AC'){nombres=ELECTRA;
   info.textContent='Estado: '+d.estado.power+' | '+d.estado.temp+'C | '+d.estado.modo+' | fan '+d.estado.fan;}
  else{nombres=d.botones||[]; info.textContent='Clonado ('+nombres.length+' botones)';}
  nombres.forEach(n=>{const b=document.createElement('button');b.className='btn-ir';
   b.textContent=n;b.onclick=()=>enviar(id,n);g.appendChild(b);});
 }
 async function enviar(id,btn){
  try{
   const res=await fetch('/api/send?id='+encodeURIComponent(id)+'&btn='+encodeURIComponent(btn));
   const d=await res.json();
   if(d.ok){
    if(d.estado){ document.getElementById('dev-info').textContent=
      'Estado: '+d.estado.power+' | '+d.estado.temp+'C | '+d.estado.modo+' | fan '+d.estado.fan; }
   } else alert('No se pudo enviar: '+d.msg);
  }catch(e){ alert('Error de red: '+e); }
 }
 function agregar(){ irShow(irDevAdd); }
 async function emitirCapturado(){
  const r=await (await fetch('/api/ir-emitir-capturado')).json();
  if(!r.ok) alert('No se pudo emitir: '+(r.msg||''));
 }
 let mapId=null, mapNombreBtn=null, mapCount=0;
 async function iniciarMapeo(){
  const n=prompt("Nombre del dispositivo nuevo:");
  if(!n||!n.trim()) return;
  const r=await (await fetch('/api/ir-map-crear?nombre='+encodeURIComponent(n.trim()))).json();
  if(!r.ok){ alert('No se pudo crear: '+(r.msg||'')); return; }
  mapId=r.id; mapCount=0;
  irShow(irMap); document.getElementById('map-titulo').textContent='RAW: '+n.trim(); pedirNombreBoton();
 }
 function pedirNombreBoton(){
  const n=prompt("Nombre del boton a capturar (ej: Power):");
  if(n===null){ preguntarMas(); return; }
  if(!n.trim()){ pedirNombreBoton(); return; }
  mapNombreBtn=n.trim(); capturarBoton();
 }
 async function capturarBoton(){
  const a=document.getElementById('map-area');
  const r=await (await fetch('/api/ir-map-capturar')).json();
  if(!r.ok){ a.innerHTML='Error al iniciar captura'; return; }
  let s=r.segundos||10;
  a.innerHTML='<h4>Capturando: '+esc(mapNombreBtn)+'</h4><p>Apreta el boton varias veces apuntando al receptor.</p><p id="map-cd" style="font-size:1.5em">'+s+'s</p>';
  const t=setInterval(()=>{ s--; const c=document.getElementById('map-cd'); if(c&&s>=0)c.textContent=s+'s'; },1000);
  setTimeout(async ()=>{
   clearInterval(t);
   const res=await (await fetch('/api/ir-map-resultado')).json();
   if(res.estado==='capturado'){ mostrarProbar(res.valores); }
   else { a.innerHTML='<p style="color:var(--hi)">No se pudo captar ninguna senal.</p>'+
     '<button class="opcion" onclick="capturarBoton()">Reintentar</button>'+
     '<button class="volver" onclick="preguntarMas()">Cancelar este boton</button>'; }
  }, s*1000+300);
 }
 function mostrarProbar(v){
  document.getElementById('map-area').innerHTML='<h4>"'+esc(mapNombreBtn)+'" capturado ('+v+' valores)</h4>'+
   '<button class="opcion" onclick="probarBoton()">Probar ahora</button>'+
   '<p class="info">Al tocar, se envia en 5s. Apunta el transmisor al dispositivo.</p>';
 }
 async function probarBoton(){
  const a=document.getElementById('map-area'); let s=5;
  a.innerHTML='<h4>Probando: '+esc(mapNombreBtn)+'</h4><p id="map-cd" style="font-size:1.5em">Enviando en '+s+'s</p>';
  const t=setInterval(()=>{ s--; const c=document.getElementById('map-cd'); if(c&&s>0)c.textContent='Enviando en '+s+'s'; },1000);
  setTimeout(async ()=>{ clearInterval(t); document.getElementById('map-cd').textContent='Enviando...'; await fetch('/api/ir-map-probar'); preguntarFunciono(); }, s*1000);
 }
 function preguntarFunciono(){
  document.getElementById('map-area').innerHTML='<h4>Ha funcionado "'+esc(mapNombreBtn)+'"?</h4>'+
   '<button class="opcion" style="background:var(--ok)" onclick="guardarBoton()">Si, guardar</button>'+
   '<button class="opcion" style="background:var(--danger)" onclick="capturarBoton()">No, reintentar</button>';
 }
 async function guardarBoton(){
  const r=await (await fetch('/api/ir-map-guardar?id='+encodeURIComponent(mapId)+'&nombre='+encodeURIComponent(mapNombreBtn))).json();
  if(!r.ok){ alert('No se pudo guardar: '+(r.msg||'')); return; }
  mapCount++; preguntarMas();
 }
 function preguntarMas(){
  document.getElementById('map-area').innerHTML='<h4>Anadir mas botones o finalizar?</h4>'+
   '<p class="info">Botones guardados: '+mapCount+'</p>'+
   '<button class="opcion" onclick="pedirNombreBoton()">Anadir +</button>'+
   '<button class="opcion" style="background:var(--ok)" onclick="finalizarMapeo()">Finalizar</button>';
 }
 async function finalizarMapeo(){
  if(mapCount===0){ alert('No capturaste ningun boton. Quedo incompleto.'); mapId=null; irInicio(); return; }
  const r=await (await fetch('/api/ir-map-finalizar?id='+encodeURIComponent(mapId))).json();
  if(!r.ok){ alert('No se pudo finalizar: '+(r.msg||'')); return; }
  alert('Dispositivo guardado ('+mapCount+' botones).');
  mapId=null; mapNombreBtn=null; irInicio();
 }
 function cancelarMapeo(){ mapId=null; mapNombreBtn=null; irInicio(); }
 function tocarIncompleto(id,nombre,nbot){
  const op=confirm('"'+nombre+'" esta incompleto ('+nbot+' botones).\n\nAceptar = Continuar editando\nCancelar = Probar los guardados');
  if(op){ mapId=id; mapCount=nbot; irShow(irMap); document.getElementById('map-titulo').textContent='Retomando: '+nombre; pedirNombreBoton(); }
  else verDispositivo(id);
 }
 // Reconocimiento por protocolo
 async function iniciarMapeoProto(){
  const n=prompt("Nombre del dispositivo nuevo:");
  if(!n||!n.trim()) return;
  const r=await (await fetch('/api/ir-mapproto-crear?nombre='+encodeURIComponent(n.trim()))).json();
  if(!r.ok){ alert('No se pudo crear: '+(r.msg||'')); return; }
  mapId=r.id; mapCount=0; irShow(irMap);
  document.getElementById('map-titulo').textContent='Protocolo: '+n.trim(); pedirNombreBotonProto();
 }
 function pedirNombreBotonProto(){
  const n=prompt("Nombre del boton a capturar (ej: Power):");
  if(n===null){ preguntarMasProto(); return; }
  if(!n.trim()){ pedirNombreBotonProto(); return; }
  mapNombreBtn=n.trim(); capturarBotonProto();
 }
 async function capturarBotonProto(){
  const a=document.getElementById('map-area');
  const r=await (await fetch('/api/ir-mapproto-capturar')).json();
  if(!r.ok){ a.innerHTML='Error al iniciar captura'; return; }
  let s=r.segundos||10;
  a.innerHTML='<h4>Capturando: '+esc(mapNombreBtn)+'</h4><p>Apunta el control y apreta la tecla.</p><p id="map-cd" style="font-size:1.5em">'+s+'s</p>';
  const t=setInterval(()=>{ s--; const c=document.getElementById('map-cd'); if(c&&s>=0)c.textContent=s+'s'; },1000);
  const poll=setInterval(async ()=>{
   const res=await (await fetch('/api/ir-mapproto-resultado')).json();
   if(res.estado==='capturado'){ clearInterval(poll); clearInterval(t); mostrarProbarProto(res); }
   else if(res.estado==='timeout'){ clearInterval(poll); clearInterval(t);
    a.innerHTML='<p style="color:var(--hi)">No se reconocio ninguna senal.</p>'+
     '<button class="opcion" onclick="capturarBotonProto()">Reintentar</button>'+
     '<button class="volver" onclick="preguntarMasProto()">Cancelar este boton</button>'; }
  }, 700);
 }
 function mostrarProbarProto(res){
  document.getElementById('map-area').innerHTML='<h4>"'+mapNombreBtn+'" reconocido</h4>'+
   '<p class="info">'+res.protocolo+' | 0x'+res.hex+' | '+res.bits+' bits</p>'+
   '<button class="opcion" onclick="probarBotonProto()">Probar ahora</button>';
 }
 async function probarBotonProto(){ await fetch('/api/ir-mapproto-probar'); preguntarFuncionoProto(); }
 function preguntarFuncionoProto(){
  document.getElementById('map-area').innerHTML='<h4>Ha funcionado "'+esc(mapNombreBtn)+'"?</h4>'+
   '<button class="opcion" style="background:var(--ok)" onclick="guardarBotonProto()">Si, guardar</button>'+
   '<button class="opcion" style="background:var(--danger)" onclick="capturarBotonProto()">No, reintentar</button>';
 }
 async function guardarBotonProto(){
  const r=await (await fetch('/api/ir-mapproto-guardar?id='+encodeURIComponent(mapId)+'&nombre='+encodeURIComponent(mapNombreBtn))).json();
  if(!r.ok){ alert('No se pudo guardar: '+(r.msg||'')); return; }
  mapCount++; preguntarMasProto();
 }
 function preguntarMasProto(){
  document.getElementById('map-area').innerHTML='<h4>Anadir mas botones o finalizar?</h4>'+
   '<p class="info">Botones guardados: '+mapCount+'</p>'+
   '<button class="opcion" onclick="pedirNombreBotonProto()">Anadir +</button>'+
   '<button class="opcion" style="background:var(--ok)" onclick="finalizarMapeo()">Finalizar</button>';
 }
 // Aires
 const AIRES=[
  {p:'MIDEA',n:'Midea'},
  {p:'MIDEA24',n:'Midea (variante 24-bit)'},
  {p:'COOLIX',n:'Coolix (genericos)'},
  {p:'ELECTRA',n:'Electra (Westpoint y genericos)'},
  {p:'GREE',n:'Gree'},
  {p:'DAIKIN',n:'Daikin'},
  {p:'FUJITSU',n:'Fujitsu'},
  {p:'MITSUBISHI',n:'Mitsubishi'},
  {p:'LG',n:'LG'},
  {p:'SAMSUNG',n:'Samsung'},
  {p:'PANASONIC',n:'Panasonic'},
  {p:'HAIER',n:'Haier'},
  {p:'HITACHI',n:'Hitachi'},
  {p:'TCL',n:'TCL'},
  {p:'KELVINATOR',n:'Kelvinator'},
  {p:'WHIRLPOOL',n:'Whirlpool'},
  {p:'CARRIER',n:'Carrier'},
  {p:'TECO',n:'Teco'},
  {p:'GOODWEATHER',n:'Goodweather (genericos)'}
 ];
 function verAires(){
  irShow(irAires);
  const c=document.getElementById('aires-lista'); c.innerHTML='';
  AIRES.forEach(a=>{ const box=document.createElement('div'); box.style.margin='10px 0';
   box.innerHTML='<b>'+a.n+'</b><br>'+
    '<button class="ajustes-btn" style="margin:6px 6px 0 0" onclick="probarAire(\''+a.p+'\')">Probar Power</button>'+
    '<button class="ajustes-btn" style="margin:6px 0 0 0;background:var(--ok)" onclick="crearAire(\''+a.p+'\')">Crear dispositivo</button>';
   c.appendChild(box); });
  document.getElementById('aires-det').textContent='';
 }
 async function probarAire(p){ const r=await (await fetch('/api/ac-probar?proto='+encodeURIComponent(p))).json(); if(!r.ok) alert('No se pudo probar: '+(r.msg||'')); }
 async function crearAire(p){
  const n=prompt('Nombre del dispositivo de aire:'); if(!n||!n.trim()) return;
  const r=await (await fetch('/api/ac-crear?proto='+encodeURIComponent(p)+'&nombre='+encodeURIComponent(n.trim()))).json();
  if(r.ok) alert('Aire creado. Disponible en Dispositivos registrados.'); else alert('No se pudo crear: '+(r.msg||''));
 }
 async function detectarAire(){
  const info=document.getElementById('aires-det'); info.textContent='Iniciando...';
  const ini=await (await fetch('/api/ac-detectar')).json();
  if(!ini.ok){ info.textContent='No se pudo iniciar'; return; }
  let seg=ini.segundos||10; info.textContent='Apunta el control del aire ('+seg+'s)';
  const t=setInterval(()=>{ seg--; if(seg>0) info.textContent='Apunta el control del aire ('+seg+'s)'; },1000);
  setTimeout(async ()=>{ clearInterval(t);
   const res=await (await fetch('/api/ir-resultado')).json();
   if(res.estado==='capturado') info.innerHTML='<b style="color:var(--ok)">Protocolo detectado:</b> '+res.protocolo+'<br>Si coincide con la lista, probalo/crealo arriba.';
   else if(res.estado==='timeout') info.innerHTML='<span style="color:var(--hi)">No se detecto ninguna senal.</span>';
   else info.textContent='Estado: '+res.estado;
  }, seg*1000+300);
 }
 // Ajustes de dispositivo IR
 let ajId=null, ajTipo=null;
 async function ajustes(){
  const d=await (await fetch('/api/device?id='+encodeURIComponent(devActual))).json();
  if(d.error){ alert('No se pudo cargar'); return; }
  ajId=devActual; ajTipo=d.tipo; irShow(irAjustes);
  document.getElementById('aj-titulo').textContent='Ajustes de '+d.nombre;
  const a=document.getElementById('aj-area'); let html='';
  html+='<div style="margin:14px 0"><b>Nombre del dispositivo</b><br>'+
    '<input id="aj-nombre" value="'+d.nombre.replace(/"/g,'&quot;')+'" style="width:70%;padding:8px;margin-top:6px">'+
    '<button class="ajustes-btn" onclick="guardarNombre()">Guardar</button></div>';
  html+='<div style="margin:14px 0"><b>Columnas</b><br>';
  for(let c=2;c<=4;c++) html+='<button class="ajustes-btn" style="margin:6px 4px 0 0'+(d.columnas==c?';background:var(--hi)':'')+'" onclick="guardarColumnas('+c+')">'+c+'</button>';
  html+='</div>';
  if(ajTipo!=='AC' && d.botones && d.botones.length){
   html+='<div style="margin:14px 0"><b>Renombrar botones</b><br>';
   d.botones.forEach(b=>{ html+='<button class="item-disp" onclick="renombrarBtn(\''+escJ(b)+'\')">'+esc(b)+'</button>'; });
   html+='</div>';
  }
  html+='<div style="margin:24px 0 8px"><button class="opcion" style="background:var(--danger)" onclick="eliminarDispositivo()">Eliminar dispositivo</button></div>';
  a.innerHTML=html;
 }
 async function guardarNombre(){
  const n=document.getElementById('aj-nombre').value.trim();
  if(!n){ alert('El nombre no puede estar vacio'); return; }
  const r=await (await fetch('/api/dev-rename?id='+encodeURIComponent(ajId)+'&nombre='+encodeURIComponent(n))).json();
  if(r.ok){ document.getElementById('aj-titulo').textContent='Ajustes de '+n; alert('Nombre actualizado'); } else alert('No se pudo: '+(r.msg||''));
 }
 async function guardarColumnas(c){
  const r=await (await fetch('/api/dev-columnas?id='+encodeURIComponent(ajId)+'&cols='+c)).json();
  if(r.ok){ ajustes(); } else alert('No se pudo: '+(r.msg||''));
 }
 async function renombrarBtn(viejo){
  const nuevo=prompt('Nuevo nombre para "'+viejo+'":', viejo);
  if(nuevo===null||!nuevo.trim()) return;
  const r=await (await fetch('/api/btn-rename?id='+encodeURIComponent(ajId)+'&viejo='+encodeURIComponent(viejo)+'&nuevo='+encodeURIComponent(nuevo.trim()))).json();
  if(r.ok){ ajustes(); } else alert('No se pudo: '+(r.msg||''));
 }
 async function eliminarDispositivo(){
  const t=document.getElementById('aj-titulo').textContent.replace('Ajustes de ','');
  if(!confirm('Seguro que quieres eliminar "'+t+'"?\n\nEsta accion no se puede deshacer.')) return;
  const r=await (await fetch('/api/dev-eliminar?id='+encodeURIComponent(ajId))).json();
  if(r.ok){ alert('Dispositivo eliminado'); ajId=null; verDispositivos(); } else alert('No se pudo eliminar: '+(r.msg||''));
 }
 function volverDeAjustes(){ if(ajId) verDispositivo(ajId); else verDispositivos(); }
 function verAyudaImport(){
  irShow(irAyuda);
  document.getElementById('ayuda-area').innerHTML=
   '<p>La forma recomendada es usar el <b>script importador</b> que pod&eacute;s descargar en la pantalla anterior (botones "Script importador Windows/GNU&nbsp;Linux"). Convierte autom&aacute;ticamente c&oacute;digos IR al formato que entiende el nodo.</p>'+
   '<h4>Qu&eacute; necesit&aacute;s</h4>'+
   '<p><b>Python 3</b> en tu PC. Windows: instalalo desde python.org (marc&aacute; "Add to PATH"). Linux: suele venir; si no, <code>sudo apt install python3</code>.</p>'+
   '<h4>De d&oacute;nde sacar los c&oacute;digos</h4>'+
   '<p>&bull; Flipper Zero (<b>.ir</b>): github.com/Lucaslhm/Flipper-IRDB<br>&bull; IRDB (<b>.csv</b>): github.com/probonopd/irdb</p>'+
   '<h4>Pasos</h4>'+
   '<p>1. Descarg&aacute; el script para tu sistema. Baja el lanzador y <code>convertir_ir.py</code>: guard&aacute; <b>los dos en la misma carpeta</b>.</p>'+
   '<p>2. <b>Windows:</b> arrastr&aacute; uno o varios archivos .ir / .csv sobre <code>convertir_ir.bat</code>.<br><b>Linux:</b> <code>./convertir_ir.sh control.ir</code> (dale permiso con <code>chmod +x</code> la primera vez).</p>'+
   '<p>3. Se genera <code>&lt;archivo&gt;_importar.txt</code> al lado. Abrilo, copi&aacute; el contenido y pegalo en el cuadro de Importar.</p>'+
   '<p class="info">El HEX/BITS que genera es el mismo valor que el nodo guarda al capturar por recepci&oacute;n IR, as&iacute; que un c&oacute;digo importado funciona igual que uno capturado en vivo. Si un bot&oacute;n usa un protocolo no soportado, se descarta al importar.</p>'+
   '<h4>Formato (por si lo arm&aacute;s a mano)</h4>'+
   '<pre style="background:var(--card);padding:10px;overflow-x:auto;font-size:.82em">nombre: TV Samsung Sala\ncolumnas: 3\nboton: Power | SAMSUNG | E0E040BF | 32</pre>'+
   '<p>Cada boton: <b>Nombre | PROTOCOLO | HEX | BITS</b>. Protocolos: NEC, SONY, SAMSUNG, RC5, RC6, PANASONIC, JVC, SHARP, LG, DENON, PIONEER.</p>'+
   '<h4>Alternativa m&aacute;s simple</h4>'+
   '<p>Si ten&eacute;s el control f&iacute;sico, us&aacute; "Buscar por recepci&oacute;n IR": captur&aacute;s cada bot&oacute;n directamente.</p>';
 }
 async function comprobarSD(){
  const el=document.getElementById('sd-estado-aj'); if(el) el.textContent='Comprobando tarjeta...';
  try{
   const d=await (await fetch('/api/sd-estado')).json();
   const btn=document.getElementById('btn-abrir-sd');
   if(d.sd && d.ajena){
    if(el) el.innerHTML='<span style="color:var(--warn)">● SD de OTRO nodo (ID '+esc(d.owner)+'). No se cargan sus reglas; corren las fijadas en memoria interna.</span><br><button class="ajustes-btn" style="margin-top:6px" onclick="adoptarSD()">Adoptar esta SD para este nodo</button>';
    if(btn) btn.disabled=false; return true;
   }
   if(d.sd){ if(el) el.innerHTML='<span style="color:var(--ok)">● microSD detectada</span>'; if(btn) btn.disabled=false; return true; }
   if(el) el.innerHTML='<span style="color:var(--danger)">● Sin microSD (insertá la tarjeta y volvé a comprobar)</span>'; if(btn) btn.disabled=true; return false;
  }catch(e){ if(el) el.textContent='Error al comprobar: '+e; return false; }
 }
 async function adoptarSD(){
  if(!confirm('Adoptar esta SD para este nodo? Se cargaran las reglas y dispositivos de esta tarjeta y dejara de avisar.')) return;
  const r=await (await fetch('/api/sd-adoptar')).json();
  if(r.ok){ alert('SD adoptada por este nodo.'); comprobarSD(); } else alert('No se pudo: '+(r.msg||''));
 }
 async function cargarAjustes(){
  comprobarSD();
  const d=await (await fetch('/api/identidad')).json();
  document.getElementById('aj-miid').value=d.mi_id;
  const c=document.getElementById('aj-peers'); c.innerHTML='';
  if(!d.peers.length) c.innerHTML='<span style="color:var(--muted)">Ninguna aun</span>';
  d.peers.forEach(p=>{
     c.innerHTML+='<div class="fila-item"><span>'+esc(p)+'</span>'+
    '<button class="ajustes-btn" style="background:var(--danger)" onclick="eliminarPeer(\''+escJ(p)+'\')">X</button></div>';
  });
  //OLED pantalla
  const pc=await (await fetch('/api/pantalla-config')).json();
  document.getElementById('p-cdia').value=pc.cdia;
  document.getElementById('p-cnoche').value=pc.cnoche;
  document.getElementById('p-hdia').value=pc.hdia;
  document.getElementById('p-hnoche').value=pc.hnoche;
  document.getElementById('p-apagar').checked=pc.apagar;
  document.getElementById('p-adesde').value=pc.adesde;
  document.getElementById('p-ahasta').value=pc.ahasta;
  document.getElementById('p-invertir').checked=pc.invertir;
  document.getElementById('p-rotacion').value=pc.rotacion;
  // Welcome message
  const bv=await (await fetch('/api/bienvenida')).json();
  document.getElementById('bienv-txt').value=bv.texto;
  document.getElementById('bienv-alt').checked=bv.alterna;
  document.getElementById('bienv-activa').checked=bv.activa;
  //lora token y sf
  const lc=await (await fetch('/api/lora-config')).json();
  document.getElementById('lora-sf').value=lc.sf;
  { const el=document.getElementById('lora-token'); el.value=''; el.placeholder=lc.token_set?'•••• (guardado · escribí para cambiar)':'Token'; }
  if(document.getElementById('lora-ttl')) document.getElementById('lora-ttl').value=lc.ttl;
  // Credenciales: cargar el usuario actual (la clave nunca se trae)
  try{ const cr=await (await fetch('/api/credenciales')).json(); if(document.getElementById('cred-user')) document.getElementById('cred-user').value=cr.user; }catch(e){}
  // Cargar tiempo
  const t=await (await fetch('/api/tiempo')).json();
  document.getElementById('aj-fechahora').textContent='Ahora: '+t.fechahora+(t.online?' (online)':' (sin internet)');
  document.getElementById('aj-tz').value=t.tz;
  const nb=document.getElementById('ntp-auto-btn'); if(nb){ nb.textContent=t.ntpauto?'Auto: ON':'Auto: OFF'; nb.style.background=t.ntpauto?'var(--ok)':'var(--danger)'; }
  // ntfy
  const nt=await (await fetch('/api/ntfy-config')).json();
  document.getElementById('ntfy-activo').checked=nt.activo;
  document.getElementById('ntfy-servidor').value=nt.servidor;
  document.getElementById('ntfy-topico').value=nt.topico;
  document.getElementById('ntfy-https').checked=nt.https;
  // Telegram
  const tg=await (await fetch('/api/tg-config')).json();
  document.getElementById('tg-activo').checked=tg.activo;
  { const el=document.getElementById('tg-token'); el.value=''; el.placeholder=tg.token_set?'•••• (guardado · escribí para cambiar)':'123456789:AAH...'; }
  document.getElementById('tg-chatid').value=tg.chatid;
  // Deteccion local
  const det=await (await fetch('/api/deteccion-local')).json();
  const db=document.getElementById('det-btn');
  db.textContent = det.activa ? 'Deteccion Local: ON' : 'Deteccion Local: OFF';
  db.style.background = det.activa ? 'var(--ok)' : 'var(--danger)';
  revelarSecretos();
  cargarWifiEstado();
 }
 // Revela los tokens guardados por 15 s al abrir Ajustes y luego los borra del navegador.
 // Si el usuario edita el campo mientras tanto, no se pisa su texto.
 function revelarSecretos(){
  fetch('/api/secretos').then(function(r){return r.json();}).then(function(s){
   var lt=document.getElementById('lora-token'), tt=document.getElementById('tg-token');
   if(lt && s.lora){ lt.value=s.lora; }
   if(tt && s.tg){ tt.value=s.tg; }
   clearTimeout(window._secTO);
   window._secTO=setTimeout(function(){
    if(lt && s.lora && lt.value===s.lora){ lt.value=''; lt.placeholder='•••• (oculto · escribí para cambiar)'; }
    if(tt && s.tg && tt.value===s.tg){ tt.value=''; tt.placeholder='•••• (oculto · escribí para cambiar)'; }
   },15000);
  }).catch(function(){});
 }
  //ntfy
 function verAyudaNtfy(){ const a=document.getElementById('ntfy-ayuda'); a.style.display=(a.style.display==='none')?'block':'none'; }
 function generarTopico(){
  const chars='abcdefghijklmnopqrstuvwxyz0123456789';
  let t='alarma-';
  for(let i=0;i<12;i++) t+=chars[Math.floor(Math.random()*chars.length)];
  document.getElementById('ntfy-topico').value=t;
 }
 function generarToken(){
  const chars='ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789';
  let t='';
  for(let i=0;i<4;i++) t+=chars[Math.floor(Math.random()*chars.length)];
  document.getElementById('lora-token').value=t;
 }
 async function guardarNtfy(){
  const p=new URLSearchParams({
   activo:document.getElementById('ntfy-activo').checked?'1':'0',
   servidor:document.getElementById('ntfy-servidor').value,
   topico:document.getElementById('ntfy-topico').value,
   https:document.getElementById('ntfy-https').checked?'1':'0'
  });
  const r=await (await fetch('/api/set-ntfy?'+p.toString())).json();
  if(r.ok) alert('Guardado'); else alert('No se pudo');
 }
 async function probarNtfy(){
  const r=await (await fetch('/api/ntfy-probar')).json();
  if(r.ok) alert('Notificacion enviada! Revisa tu celular (app ntfy suscripta al topico).');
  else alert('No se pudo: '+(r.msg||''));
 }
  // Telegram
   function verAyudaTg(){ document.getElementById('tg-ayuda').style.display='block'; }
 async function guardarTg(){
  const p=new URLSearchParams({
   activo:document.getElementById('tg-activo').checked?'1':'0',
   token:document.getElementById('tg-token').value,
   chatid:document.getElementById('tg-chatid').value
  });
  const r=await (await fetch('/api/set-tg?'+p.toString())).json();
  if(r.ok) alert('Guardado'); else alert('No se pudo');
 }
 async function probarTg(){
  const r=await (await fetch('/api/tg-probar')).json();
  if(r.ok) alert('Notificacion enviada! Revisa el grupo/chat de Telegram.');
  else alert('No se pudo: '+(r.msg||''));
 }
 async function togglePantalla(){ await fetch('/api/pantalla-toggle'); }
 async function guardarPantalla(){
  const p=new URLSearchParams({
   cdia:document.getElementById('p-cdia').value, cnoche:document.getElementById('p-cnoche').value,
   hdia:document.getElementById('p-hdia').value, hnoche:document.getElementById('p-hnoche').value,
   apagar:document.getElementById('p-apagar').checked?'1':'0',
   adesde:document.getElementById('p-adesde').value, ahasta:document.getElementById('p-ahasta').value,
   invertir:document.getElementById('p-invertir').checked?'1':'0',
   rotacion:document.getElementById('p-rotacion').value
  });
  const r=await (await fetch('/api/set-pantalla?'+p.toString())).json();
  if(r.ok){ if(r.reiniciar){ if(confirm('La rotacion requiere reiniciar. Reiniciar ahora?')){ await fetch('/api/reiniciar'); alert('Reiniciando...'); } } else alert('Guardado'); }
  else alert('No se pudo');
 }
 async function guardarBienvenida(){
  const t=document.getElementById('bienv-txt').value;
  const a=document.getElementById('bienv-alt').checked?'1':'0';
  const act=document.getElementById('bienv-activa').checked?'1':'0';
  const r=await (await fetch('/api/set-bienvenida?texto='+encodeURIComponent(t)+'&alterna='+a+'&activa='+act)).json();
  if(r.ok) alert('Bienvenida guardada. Se vera al reiniciar.'); else alert('No se pudo');
 }
 async function guardarSF(){
  const sf=document.getElementById('lora-sf').value;
  if(!confirm('Cambiar el SF reinicia el nodo. Recorda cambiarlo tambien en los otros nodos. Continuar?')) return;
  const r=await (await fetch('/api/set-lora-sf?sf='+sf)).json();
  if(r.ok){ alert('SF guardado. Reiniciando...'); } else alert('No se pudo: '+(r.msg||''));
 }
 async function guardarToken(){
  const t=document.getElementById('lora-token').value.trim();
  if(!t){ alert('Poné un token'); return; }
  if(!confirm('Cambiar el token reinicia el nodo. Recorda cambiarlo tambien en los otros nodos. Continuar?')) return;
  const r=await (await fetch('/api/set-lora-token?token='+encodeURIComponent(t))).json();
  if(r.ok){ alert('Token guardado. Reiniciando...'); } else alert('No se pudo: '+(r.msg||''));
 }
 async function guardarTtl(){
  const v=document.getElementById('lora-ttl').value;
  if(!/^[0-9]+$/.test(v) || parseInt(v,10)<1 || parseInt(v,10)>6){ alert('El TTL debe ser un entero de 1 a 6'); return; }
  const r=await (await fetch('/api/set-relay-ttl?ttl='+parseInt(v,10))).json();
  if(r.ok){ alert('Saltos del relay guardados: '+r.ttl+'. No reinicia; recorda usar el mismo valor en los otros nodos.'); } else alert('No se pudo: '+(r.msg||''));
 }
 function ayudaCredenciales(){ const a=document.getElementById('cred-ayuda'); a.style.display=(a.style.display==='none')?'block':'none'; }
 async function guardarCredenciales(){
  const u=document.getElementById('cred-user').value.trim(), p=document.getElementById('cred-pass').value;
  if(u.length<1||u.length>32||p.length<1||p.length>32){ alert('Usuario y clave: 1 a 32 caracteres'); return; }
  if(u.indexOf(':')>=0){ alert('El usuario no puede contener ":"'); return; }
  if(!confirm('Vas a cambiar las credenciales del portal. Despues tendras que iniciar sesion de nuevo. Continuar?')) return;
  try{
   const r=await (await fetch('/api/set-credenciales?user='+encodeURIComponent(u)+'&pass='+encodeURIComponent(p))).json();
   if(r.ok){ alert('Credenciales cambiadas. Vas a tener que iniciar sesion de nuevo.'); location.reload(); }
   else alert('No se pudo: '+(r.msg||''));
  }catch(e){ alert('Error: '+e); }
 }
  async function toggleDeteccion(){
  const r=await (await fetch('/api/toggle-deteccion')).json();
  if(r.ok) cargarAjustes();
 }
 async function guardarMiId(){
  const id=document.getElementById('aj-miid').value.trim();
  if(!id){ alert('Escribi un ID'); return; }
  const r=await (await fetch('/api/set-miid?id='+encodeURIComponent(id))).json();
  if(r.ok) alert('ID guardado. Reinicia para aplicar en toda la red.'); else alert('No se pudo: '+(r.msg||''));
 }
 async function cargarWifiEstado(){
  const d=await (await fetch('/api/wifi-estado')).json();
  let txt='Modo: '+d.modo;
  if(d.modo==='STA') txt+=' | Red: '+d.ssid+' | IP: '+d.ip+' | Señal: '+d.rssi+' dBm ('+d.calidad+'%)';
  else txt+=' | AP: '+d.ap_nombre+' | IP: '+d.ip+(d.clientes!==undefined?' | Conectados: '+d.clientes:'');
  const we=document.getElementById('wifi-estado'); we.innerHTML='';
  const l1=document.createElement('div'); l1.textContent=txt; we.appendChild(l1);   // linea 1: WiFi
  if(d.ap_activo){ const l2=document.createElement('div'); l2.style.marginTop='2px'; l2.textContent='AP propio: '+d.ap_nombre+' ('+(d.ap_ip||'192.168.4.1')+')'; we.appendChild(l2); }  // linea 2: AP propio
  // Cargar redes guardadas
  const redes=await (await fetch('/api/wifi-redes')).json();
  const cont=document.getElementById('wifi-lista-guardadas');
  if(!redes.length){ cont.innerHTML='<span style="color:var(--muted)">Ninguna red guardada</span>'; }
  else { cont.innerHTML='';
   redes.forEach((s,i)=>{
    const e=escJ(s);
    cont.innerHTML+='<div class="fila-item">'+
     '<span><button class="ajustes-btn" style="background:var(--accent2);margin-right:6px" title="Configurar red" onclick="abrirConfigRed(\''+e+'\')">&#9881;</button>'+
     (i===0?'<b>'+esc(s)+' (prioritaria)</b>':esc(s))+'</span>'+
     '<button class="ajustes-btn" style="background:var(--danger)" onclick="eliminarRed(\''+e+'\')">X</button></div>';
   });
  }
  const btn=document.getElementById('btn-forzar-ap');
  btn.textContent = d.forzar_ap ? 'Forzar AP: ON' : 'Forzar AP: OFF';
  btn.style.background = d.forzar_ap ? 'var(--ok)' : 'var(--accent2)';
  const b2=document.getElementById('btn-apsta');
  if(b2){ b2.textContent = d.ap_simultaneo ? 'AP+STA: ON' : 'AP+STA: OFF';
          b2.style.background = d.ap_simultaneo ? 'var(--ok)' : 'var(--accent2)'; }
 }
 async function escanearWifi(){
  const c=document.getElementById('wifi-lista'); c.innerHTML='Escaneando...';
  // El scan es asincrono: reintentamos hasta que este listo
  for(let intento=0;intento<10;intento++){
   const d=await (await fetch('/api/wifi-scan')).json();
   if(d.estado==='listo'){
    if(!d.redes.length){ c.innerHTML='<span style="color:var(--muted)">No se encontraron redes</span>'; return; }
    c.innerHTML='';
    d.redes.forEach(red=>{
     c.innerHTML+='<button class="item-disp" onclick="elegirRed(\''+escJ(red.ssid)+'\')">'+
      esc(red.ssid)+(red.abierta?' (abierta)':' 🔒')+' - '+red.calidad+'% ('+red.rssi+' dBm)</button>';
    });
    return;
   }
   await new Promise(r=>setTimeout(r,1000));
  }
  c.innerHTML='Timeout al escanear, reintentá';
 }
 function elegirRed(ssid){
  document.getElementById('wifi-ssid-man').value=ssid;
  document.getElementById('wifi-pass-man').focus();
 }
 async function guardarWifiManual(){
  const ssid=document.getElementById('wifi-ssid-man').value.trim();
  const pass=document.getElementById('wifi-pass-man').value;
  if(!ssid){ alert('Ingresá un SSID'); return; }
  if(!confirm('El nodo va a reiniciar para conectarse a "'+ssid+'". Continuar?')) return;
  splashReinicio();
  try{ await fetch('/api/wifi-guardar?ssid='+encodeURIComponent(ssid)+'&pass='+encodeURIComponent(pass)); }catch(e){}
 }
 async function eliminarRed(ssid){
  if(!confirm('Eliminar la red "'+ssid+'"?')) return;
  const r=await (await fetch('/api/wifi-eliminar-red?ssid='+encodeURIComponent(ssid))).json();
  if(r.ok) cargarWifiEstado(); else alert('No se pudo: '+(r.msg||''));
 }
 async function toggleForzarAP(){
  if(!confirm('Cambiar modo AP forzado? El nodo reiniciara.')) return;
  splashReinicio();
  try{ await fetch('/api/wifi-forzar-ap'); }catch(e){}
 }
 async function toggleApSta(){
  try{
   const r=await (await fetch('/api/wifi-apsta')).json();
   if(!r.ok){ alert('No se pudo'); return; }
   if(r.apsta && !r.en_sta) alert('AP+STA activado. Como ahora estas en modo AP (sin red), se aplicara cuando el nodo se conecte a tu WiFi.');
   else if(r.apsta) alert('AP+STA activado. Ya podes conectarte al AP del nodo para entrar al portal directo (mira la IP del AP en el estado o en el OLED).');
   setTimeout(cargarWifiEstado, 800);
  }catch(e){ alert('No se pudo'); }
 }
 // --- Configuracion manual (IP estatica) por red guardada ---
 function validaIP(s){ return /^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$/.test(s) && s.split('.').every(function(o){return +o>=0 && +o<=255;}); }
 function mismaSubred(ip,gw,mask){ const a=ip.split('.').map(Number),g=gw.split('.').map(Number),m=mask.split('.').map(Number); for(let i=0;i<4;i++){ if((a[i]&m[i])!==(g[i]&m[i])) return false; } return true; }
 function filaCfg(lbl,id,val){ return '<div style="margin:6px 0"><label style="display:block;font-size:.9em;color:var(--info)">'+lbl+'</label><input id="'+id+'" style="width:90%;padding:6px" placeholder="0.0.0.0" value="'+(val||'')+'"></div>'; }
 async function abrirConfigRed(ssid){
  let d; try{ d=await (await fetch('/api/wifi-config?ssid='+encodeURIComponent(ssid))).json(); }catch(e){ alert('No se pudo cargar'); return; }
  if(!d.ok){ alert('No se pudo cargar la red'); return; }
  const esc=ssid.replace(/'/g,"\\'");
  let h='<button class="volver" onclick="cerrarConfigRed()">&larr; Volver</button>';
  h+='<h4 style="margin:6px 0">Red: '+ssid+'</h4>';
  h+='<p class="info">'+(d.conectada?('Conectada ahora &bull; IP actual: '+d.ip_actual+' &bull; Senal: '+d.rssi+' dBm'):'No es la red conectada en este momento.')+'</p>';
  h+='<label style="display:flex;align-items:center;gap:8px;margin:12px 0"><input type="checkbox" id="cfg-manual" '+(d.manual?'checked':'')+' onchange="cfgRedModoUI()"> <b>Configuracion manual (IP estatica)</b></label>';
  h+='<div id="cfg-auto" style="display:'+(d.manual?'none':'block')+'"><p class="info">Configuracion automatica (DHCP): la red asigna sola la IP, la puerta de enlace y el DNS. Es lo recomendado.</p></div>';
  h+='<div id="cfg-man" style="display:'+(d.manual?'block':'none')+'">'+
     filaCfg('IP','cfg-ip',d.ip)+
     filaCfg('Puerta de enlace (gateway)','cfg-gw',d.gw)+
     filaCfg('Mascara de subred','cfg-mask',d.mask||'255.255.255.0')+
     filaCfg('DNS (opcional, por defecto el gateway)','cfg-dns',d.dns)+
     '<p class="info" style="color:var(--aviso)">Una IP fija mal configurada puede dejar el nodo inaccesible por WiFi. Si pasa, recuperala forzando el modo AP (boton BOOT 13-20s o desde aca si podes entrar).</p>'+
     '<label style="display:flex;align-items:center;gap:8px;margin:10px 0"><input type="checkbox" id="cfg-validar" checked> Validar datos para esta red</label>'+
     '<p class="info" style="font-size:.82em">Si esta tildado, antes de guardar se comprueba que la IP y la puerta de enlace esten en la misma subred (evita dejar el nodo inaccesible). Destildalo solo si queres control absoluto, aun con valores que podrian estar mal.</p></div>';
  h+='<button class="ajustes-btn" style="background:var(--ok)" onclick="guardarConfigRed(\''+esc+'\')">Guardar y reiniciar</button>';
  const p=document.getElementById('wifi-config-panel'); p.innerHTML=h;
  document.getElementById('wifi-main').style.display='none'; p.style.display='block';
 }
 function cfgRedModoUI(){ const m=document.getElementById('cfg-manual').checked; document.getElementById('cfg-auto').style.display=m?'none':'block'; document.getElementById('cfg-man').style.display=m?'block':'none'; }
 function cerrarConfigRed(){ document.getElementById('wifi-config-panel').style.display='none'; document.getElementById('wifi-main').style.display='block'; cargarWifiEstado(); }
 async function guardarConfigRed(ssid){
  const manual=document.getElementById('cfg-manual').checked;
  let q='/api/wifi-config-guardar?ssid='+encodeURIComponent(ssid)+'&manual='+(manual?'1':'0');
  if(manual){
   const ip=document.getElementById('cfg-ip').value.trim(), gw=document.getElementById('cfg-gw').value.trim(), mask=document.getElementById('cfg-mask').value.trim(), dns=document.getElementById('cfg-dns').value.trim();
   if(!validaIP(ip)||!validaIP(gw)||!validaIP(mask)){ alert('IP, puerta de enlace y mascara deben ser direcciones validas (ej: 192.168.0.50)'); return; }
   if(dns&&!validaIP(dns)){ alert('El DNS no es una direccion valida'); return; }
   const val=document.getElementById('cfg-validar');
   if((!val||val.checked) && !mismaSubred(ip,gw,mask)){
    alert('La IP ('+ip+') y la puerta de enlace ('+gw+') no estan en la misma subred segun la mascara '+mask+'. Con estos valores el nodo quedaria inaccesible.\n\nCorregilos (p.ej. si el gateway es 192.168.88.1, la IP debe ser 192.168.88.x), o destilda "Validar datos para esta red" si estas seguro.'); return;
   }
   q+='&ip='+encodeURIComponent(ip)+'&gw='+encodeURIComponent(gw)+'&mask='+encodeURIComponent(mask)+'&dns='+encodeURIComponent(dns);
  }
  if(!confirm('Guardar y reiniciar el nodo para aplicar la configuracion?')) return;
  splashReinicio();
  try{ await fetch(q); }catch(e){}
 }
 async function agregarPeer(){
  const id=document.getElementById('aj-nuevopeer').value.trim();
  if(!id){ alert('Escribi un ID'); return; }
  const r=await (await fetch('/api/add-peer?id='+encodeURIComponent(id))).json();
  if(r.ok){ document.getElementById('aj-nuevopeer').value=''; cargarAjustes(); } else alert('No se pudo: '+(r.msg||''));
 }
 async function eliminarPeer(id){
  const r=await (await fetch('/api/del-peer?id='+encodeURIComponent(id))).json();
  if(r.ok) cargarAjustes(); else alert('No se pudo: '+(r.msg||''));
 }
 async function guardarTz(){
  const tz=document.getElementById('aj-tz').value;
  const r=await (await fetch('/api/set-tz?tz='+tz)).json();
  if(r.ok){ alert('Zona guardada'); cargarAjustes(); } else alert('No se pudo: '+(r.msg||''));
 }
 async function guardarHoraManual(){
  const f=document.getElementById('aj-fecha').value;   // yyyy-mm-dd
  const h=document.getElementById('aj-time').value;    // hh:mm
  if(!f||!h){ alert('Elegi fecha y hora'); return; }
  const [y,mo,d]=f.split('-'); const [hh,mi]=h.split(':');
  const r=await (await fetch('/api/set-hora?y='+y+'&mo='+mo+'&d='+d+'&h='+hh+'&mi='+mi)).json();
  if(r.ok){ alert('Hora seteada'); cargarAjustes(); } else alert('No se pudo: '+(r.msg||''));
 }
 async function syncNTP(){
  const r=await (await fetch('/api/sync-ntp')).json();
  if(r.ok){ alert('Sincronizado con internet'); cargarAjustes(); } else alert('No se pudo: '+(r.msg||''));
 }
 async function toggleNtpAuto(){
  const r=await (await fetch('/api/set-ntp-auto')).json();
  if(r.ok) cargarAjustes(); else alert('No se pudo');
 }
 async function toggleIrTab(){
  const r=await (await fetch('/api/set-irtab')).json();
  if(!r.ok){ alert('No se pudo'); return; }
  const ti=document.getElementById('tab-ir'); if(ti) ti.style.display=r.irtab?'':'none';
  const ib=document.getElementById('irtab-btn'); if(ib){ ib.textContent=r.irtab?'Pestana IR: ON':'Pestana IR: OFF'; ib.style.background=r.irtab?'var(--ok)':'var(--danger)'; }
  if(!r.irtab){ const cur=document.querySelector('.tabs .activo'); if(cur&&cur.id==='tab-ir') verTab(1,document.querySelector('.tabs button')); }
  alert('Reinicia el nodo para aplicar el cambio en los pines GPIO25/GPIO34 (liberarlos para Automatismo o devolverlos al IR).');
 }

 async function fwComprobar(){
  const el=document.getElementById('fw-estado'); el.textContent='Comprobando...';
  const bi=document.getElementById('btn-fw-inst'); if(bi) bi.disabled=true;
  try{
   const d=await (await fetch('/api/fw-info')).json();
   if(!d.sd){ el.innerHTML='<span style="color:var(--danger)">Sin microSD insertada</span>'; return; }
   if(!d.bin){ el.innerHTML='<span style="color:var(--warn)">No se encontro /firmware.bin en la raiz de la SD</span>'; return; }
   el.innerHTML=d.md5?('<span style="color:var(--ok)">firmware.bin: '+(d.size/1024).toFixed(0)+' KB &middot; MD5 presente (se verificara)</span>'):('<span style="color:var(--warn)">firmware.bin: '+(d.size/1024).toFixed(0)+' KB &middot; falta firmware.md5 (obligatorio): no se puede instalar</span>');
   if(bi) bi.disabled=!d.md5;
  }catch(e){ el.textContent='Error: '+e; }
 }
 async function fwInstalar(){
  if(!confirm('Instalar el firmware desde la microSD?\n\nEl nodo se reiniciara al terminar. NO cortes la energia durante el proceso.')) return;
  try{
   const d=await (await fetch('/api/fw-update')).json();
   if(d.ok){ alert('Actualizacion iniciada. Segui el progreso en la pantalla OLED del nodo; se reiniciara solo al terminar. Volve a entrar al portal en ~30 segundos.'); }
   else alert('No se pudo: '+(d.msg||''));
  }catch(e){ alert('Error de red: '+e); }
 }
 // Subir el firmware.bin directamente desde el navegador (sin microSD), con barra de progreso.
 // Paso 1: leer el firmware.md5 (del lado del navegador) y recien ahi habilitar la carga del .bin.
 function fwCargarMd5(){
  const f=document.getElementById('fw-md5').files[0];
  const est=document.getElementById('fw-up-estado');
  if(!f){ alert('Elegí el archivo firmware.md5'); return; }
  const rd=new FileReader();
  rd.onload=function(){ const m=(rd.result||'').trim().toLowerCase().match(/[0-9a-f]{32}/);
   if(!m){ est.textContent='El MD5 no es válido (se esperan 32 caracteres hexadecimales).'; window._fwmd5=''; document.getElementById('fw-bin-box').style.display='none'; return; }
   window._fwmd5=m[0]; document.getElementById('fw-bin-box').style.display='block';
   est.textContent='MD5 cargado ('+m[0].slice(0,8)+'…). Ahora elegí el firmware.bin.'; };
  rd.onerror=function(){ est.textContent='No se pudo leer el archivo MD5.'; };
  rd.readAsText(f);
 }
 // Paso 2: subir el .bin (el MD5 viaja como parametro y el nodo lo valida antes de instalar).
 function fwSubir(){
  if(!window._fwmd5){ alert('Primero cargá el firmware.md5'); return; }
  const f=document.getElementById('fw-file').files[0];
  if(!f){ alert('Elegí el archivo firmware.bin'); return; }
  if(!confirm('¿Instalar este firmware?\n\nEl nodo se reiniciará al terminar. NO cortes la energía durante el proceso.')) return;
  const est=document.getElementById('fw-up-estado'), bar=document.getElementById('fw-up-bar'), fill=document.getElementById('fw-up-fill'), btn=document.getElementById('btn-fw-up');
  const fd=new FormData(); fd.append('firmware', f, f.name);
  const x=new XMLHttpRequest(); x.open('POST','/api/fw-upload?md5='+encodeURIComponent(window._fwmd5));
  bar.style.display='block'; btn.disabled=true; est.textContent='Subiendo...';
  x.upload.onprogress=function(e){ if(e.lengthComputable){ const p=Math.round(e.loaded*100/e.total); fill.style.width=p+'%'; est.textContent='Subiendo '+p+'%'; } };
  x.onload=function(){ btn.disabled=false; if(x.status===200){ fill.style.width='100%'; est.textContent='Instalado. El nodo se está reiniciando con la versión nueva; volvé a entrar al portal en ~30 segundos.'; } else { est.textContent='Error: '+(x.responseText||('HTTP '+x.status)); } };
  x.onerror=function(){ btn.disabled=false; est.textContent='Error de conexión durante la subida.'; };
  x.send(fd);
 }

 // Pantalla de aviso de reinicio, reutilizable (reinicio manual, cambio de WiFi, forzar AP)
 function splashReinicio(){
  document.body.innerHTML='<div style="position:fixed;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center;background:var(--bg);text-align:center;padding:20px;box-sizing:border-box">'+
   '<div style="font-size:2.6em;font-weight:700;letter-spacing:3px;color:var(--hi)">REINICIANDO...</div>'+
   '<div style="font-size:1.1em;margin-top:18px;color:var(--info)">Recargue esta p&aacute;gina cuando el nodo haya terminado de iniciar.</div></div>';
 }
 async function reiniciarNodo(){
  if(!confirm('Reiniciar el nodo ahora?')) return;
  splashReinicio();
  try{ await fetch('/api/reiniciar'); }catch(e){}
 }
  
 async function resetTotal(){
  if(!confirm('¿Realmente deseas resetear TODAS las configuraciones?\n\nEsto borra config, dispositivos IR, reglas y todo. No se puede deshacer.')) return;
  // Segunda confirmacion
  if(!confirm('¿Realmente estas seguro?\n\nUltima oportunidad para cancelar. El sistema volvera de fabrica.')) return;
  await fetch('/api/reset-total');
  alert('Reseteando todo. El sistema se reinicia de fabrica. Reconectate en unos segundos.');
 }

  let condiciones=[];   // array de condiciones en el formulario
 function agregarCondicion(){
  if(condiciones.length>=5){ alert('Maximo 5 condiciones'); return; }
  condiciones.push({tipo:'TEMP', p1:'>', p2:'', negada:false});
  renderCondiciones();
 }
 function quitarCondicion(i){ condiciones.splice(i,1); renderCondiciones(); }
 function renderCondiciones(){
  const c=document.getElementById('rg-cond-lista'); c.innerHTML='';
  condiciones.forEach((cond,i)=>{
   const box=document.createElement('div');
   box.style.cssText='background:var(--card);border:1px solid var(--accent);border-radius:8px;padding:8px;margin:6px 0';
   let campos='';
   // Selector de tipo
   campos+='<select onchange="condCambiaTipo('+i+',this.value)" style="padding:4px">'+
    '<option value="TEMP"'+(cond.tipo==='TEMP'?' selected':'')+'>Temperatura</option>'+
    '<option value="VENTANA_HORARIA"'+(cond.tipo==='VENTANA_HORARIA'?' selected':'')+'>Ventana horaria</option>'+
    '<option value="DIA_SEMANA"'+(cond.tipo==='DIA_SEMANA'?' selected':'')+'>Dia de la semana</option>'+
    '<option value="RANGO_FECHA"'+(cond.tipo==='RANGO_FECHA'?' selected':'')+'>Rango de fechas</option>'+
    '</select> ';
   // Campos segun tipo
   if(cond.tipo==='TEMP'){
    campos+='<select onchange="condSet('+i+',\'p1\',this.value)" style="padding:4px"><option value="&gt;"'+(cond.p1==='>'?' selected':'')+'>mayor</option><option value="&lt;"'+(cond.p1==='<'?' selected':'')+'>menor</option></select> ';
    campos+='<input type="number" value="'+cond.p2+'" onchange="condSet('+i+',\'p2\',this.value)" style="width:60px;padding:4px" placeholder="C">';
   } else if(cond.tipo==='VENTANA_HORARIA'){
    campos+='de <input type="time" value="'+cond.p1+'" onchange="condSet('+i+',\'p1\',this.value)" style="padding:4px"> a ';
    campos+='<input type="time" value="'+cond.p2+'" onchange="condSet('+i+',\'p2\',this.value)" style="padding:4px">';
    campos+='<div class="info" style="font-size:.82em;margin-top:4px">Si el inicio es mayor que el fin, cruza la medianoche (ej. 20:00 a 06:00).</div>';
   } else if(cond.tipo==='DIA_SEMANA'){
    const dias=['Lu','Ma','Mi','Ju','Vi','Sa','Do']; const m=(cond.p1||'0000000').padEnd(7,'0');
    campos+='<div style="display:flex;gap:6px;flex-wrap:wrap;margin-top:2px">';
    for(let k=0;k<7;k++) campos+='<label style="font-size:.82em"><input type="checkbox" '+(m.charAt(k)==='1'?'checked':'')+' onchange="condDiaSet('+i+','+k+',this.checked)"> '+dias[k]+'</label>';
    campos+='</div>';
   } else if(cond.tipo==='RANGO_FECHA'){
    campos+='<input type="date" value="'+cond.p1+'" onchange="condSet('+i+',\'p1\',this.value)" style="padding:4px"> a ';
    campos+='<input type="date" value="'+cond.p2+'" onchange="condSet('+i+',\'p2\',this.value)" style="padding:4px">';
   }
   campos+='<div style="margin-top:4px"><label style="font-size:.82em"><input type="checkbox" '+(cond.negada?'checked':'')+' onchange="condSet('+i+',\'negada\',this.checked)"> Negar (NO)</label>'+
    '<button class="ajustes-btn" style="background:var(--danger);float:right;padding:2px 8px" onclick="quitarCondicion('+i+')">X</button></div>';
   box.innerHTML=campos;
   c.appendChild(box);
  });
 }
 function condSet(i,campo,val){ condiciones[i][campo]=(campo==='p1'?val.replace('&gt;','>').replace('&lt;','<'):val); }
 function condDiaSet(i,pos,on){ let m=(condiciones[i].p1||'0000000').padEnd(7,'0').split(''); m[pos]=on?'1':'0'; condiciones[i].p1=m.join(''); }
 function condCambiaTipo(i,tipo){ condiciones[i].tipo=tipo; condiciones[i].p1=(tipo==='TEMP'?'>':(tipo==='DIA_SEMANA'?'1111100':'')); condiciones[i].p2=''; renderCondiciones(); }

 let reglaSinSD=false;   // esta regla se fija (o no) en memoria interna
 function renderSinSDBtn(){
  const b=document.getElementById('rg-sinsd-btn'); if(!b) return;
  b.style.background=reglaSinSD?'var(--ok)':'var(--danger)';
  b.textContent='Disponible sin SD: '+(reglaSinSD?'ON':'OFF');
 }
 function toggleReglaSinSD(){ reglaSinSD=!reglaSinSD; renderSinSDBtn(); }
 function mostrarFormRegla(){
  editandoId=null;   // <-- modo creación
  document.getElementById('autom-lista-vista').style.display='none';
  document.getElementById('autom-form-vista').style.display='block';
  document.getElementById('rg-nombre').value='';
  reglaSinSD=false; renderSinSDBtn();
  { const ev=document.getElementById('rg-evento'); if(ev) ev.checked=false; }
  condiciones=[];
  renderCondiciones();
  actualizarCamposDisp();
  actualizarCamposAcc();
 }
 function ocultarFormRegla(){
  document.getElementById('autom-form-vista').style.display='none';
  document.getElementById('autom-lista-vista').style.display='block';
  cargarReglas();
 }
 // Campos dinamicos del disparador
 function actualizarCamposDisp(){
  const t=document.getElementById('rg-dtipo').value;
  const c=document.getElementById('rg-disp-campos');
  if(t==='HORA') c.innerHTML='<input id="d-hora" type="time" style="padding:6px">';
  else if(t==='FECHA') c.innerHTML='<input id="d-fecha" type="date" style="padding:6px"> <input id="d-fhora" type="time" style="padding:6px">';
  else if(t==='TEMP') c.innerHTML='<select id="d-comp" style="padding:6px"><option value="&gt;">mayor que</option><option value="&lt;">menor que</option></select> <input id="d-valor" type="number" style="width:70px;padding:6px" placeholder="C">';
  else if(t==='HUMO') c.innerHTML='<select id="d-comp" style="padding:6px"><option value="&gt;">mayor que</option><option value="&lt;">menor que</option></select> <input id="d-valor" type="number" min="0" max="4095" style="width:90px;padding:6px" placeholder="humo 0-4095"><p class="info" style="margin-top:6px">Valor crudo del MQ-2. Requiere la detecci&oacute;n local activada. Para referencia, los umbrales de alarma se ven en la pesta&ntilde;a Alarma.</p>';
  else if(t==='PERIODICO') c.innerHTML='Cada <input id="d-min" type="number" min="1" step="1" style="width:70px;padding:6px" placeholder="min"> minuto(s)<p class="info" style="margin-top:6px">El primer disparo ocurre reci&eacute;n tras ese intervalo (no al arrancar). &Uacute;til para enviar estado por LoRa o notificaciones peri&oacute;dicas.</p>';
  else if(t==='ARRANQUE') c.innerHTML='<p class="info">Se dispara una sola vez, unos segundos despu&eacute;s de que el nodo inicia. &Uacute;til para avisar que arranc&oacute; (ej. notificaci&oacute;n o LoRa).</p>';
  else if(t==='BOOT') c.innerHTML='<p class="info">Se dispara con un <b>toque corto</b> del bot&oacute;n BOOT del nodo (hasta 2 s), siempre que la alarma no est&eacute; sonando (en ese caso el toque la silencia). &Uacute;til para asignarle una acci&oacute;n propia, por ejemplo enviar un comando LoRa para silenciar o activar la alarma de otro nodo.</p>';
  else if(t==='LORA') c.innerHTML='<input id="d-cmd" style="width:70%;padding:6px" placeholder="Nombre del comando (ej: LUZ_AULA)">';
  else if(t==='ALARMA') c.innerHTML='<select id="d-alarma" style="padding:6px"><option value="inicio">se activa (incendio)</option><option value="fin">se resetea</option></select>';
  else if(t==='PIN'){
   // Consultar si la deteccion local esta activa para mostrar los pines correctos
   fetch('/api/deteccion-local').then(res=>res.json()).then(d=>{
    if(document.getElementById('rg-dtipo').value!=='PIN') return;   // cambio de tipo mientras cargaba
    let pines='<option value="39">GPIO39 (siempre disponible, requiere pull-up externo)</option>';
    if(!d.activa){
     pines+='<option value="36">GPIO36 (humo - deteccion local OFF, pull-up externo)</option>';
     pines+='<option value="35">GPIO35 (llama - deteccion local OFF, pull-up externo)</option>';
     pines+='<option value="4">GPIO4 (temp - deteccion local OFF, pull-up interno)</option>';
    }
    if(!d.irtab){
     pines+='<option value="34">GPIO34 (IR RX - pestana IR OFF, pull-up externo)</option>';
     pines+='<option value="25">GPIO25 (IR TX - pestana IR OFF)</option>';
    }
    c.innerHTML='<select id="d-pin" style="padding:6px">'+pines+'</select> '+
     '<select id="d-pinmodo" style="padding:6px"><option value="NA">Normalmente Abierto (NA)</option><option value="NC">Normalmente Cerrado (NC)</option></select>'+
     '<p class="info" style="margin-top:6px">NA: dispara al cerrarse el circuito. NC: al abrirse. Para sensores con relé (contacto seco), usa NA. Para PIR (activo en alto), usa NC.</p>'+
     '<div style="margin-top:8px">Bloqueo tras disparo (opcional): <input id="d-pincd" type="number" min="0" step="1" style="width:70px;padding:6px" placeholder="0"> minuto(s)</div>'+
     '<p class="info" style="margin-top:4px">0 = sin bloqueo (lectura continua). Util para PIR: p.ej. 10 min evita el spam de disparos; tras detectar, ejecuta y no vuelve a leer hasta pasados los 10 min.</p>';
   });
  }
 }
 // Campos dinamicos de la accion
 async function actualizarCamposAcc(){
  const t=document.getElementById('rg-atipo').value;
  const c=document.getElementById('rg-acc-campos');
  if(t==='IR'){
   c.innerHTML='Cargando dispositivos...';
   const devs=await (await fetch('/api/devices')).json();
   if(document.getElementById('rg-atipo').value!==t) return;   // cambio de accion mientras cargaba
   let h='<select id="a-dev" onchange="cargarBotonesDev()" style="width:90%;padding:6px"><option value="">-- dispositivo --</option>';
   devs.forEach(d=>h+='<option value="'+d.id+'">'+d.nombre+'</option>');
   h+='</select><div id="a-botones" style="margin-top:6px"></div>';
   c.innerHTML=h;
  }
  else if(t==='ALARMA') c.innerHTML='<select id="a-val" style="padding:6px"><option value="on">Activar</option><option value="off">Desactivar</option></select>';
  else if(t==='RELE') c.innerHTML='<select id="a-val" onchange="releTimerUI()" style="padding:6px"><option value="on">Encender</option><option value="off">Apagar</option><option value="toggle">Alternar</option><option value="timer">Temporizador</option></select><div id="a-timer" style="display:none;margin-top:8px"><select id="a-timer-est" style="padding:6px"><option value="on">Encender</option><option value="off">Apagar</option></select> por <input id="a-timer-min" type="number" min="1" step="1" style="width:70px;padding:6px" placeholder="min"> minuto(s), luego cambia de estado.<p class="info" style="margin-top:4px">Cada disparo reinicia el temporizador (con PIR: se mantiene mientras haya movimiento).</p></div><div style="margin-top:8px"><button type="button" onclick="probarRele(\'on\')" style="padding:6px 10px;margin-right:6px;background:var(--ok);color:#fff;border:none;border-radius:8px;cursor:pointer">Probar: encender</button><button type="button" onclick="probarRele(\'off\')" style="padding:6px 10px;background:var(--danger);color:#fff;border:none;border-radius:8px;cursor:pointer">Probar: apagar</button><span id="rele-test-res" style="margin-left:10px;color:var(--info)"></span><p class="info" style="margin-top:6px">Prueba directa del rele (GPIO12), no guarda la regla. Sirve para verificar el cableado.</p></div>';
  else if(t==='SALIDA25'){
   const d=await (await fetch('/api/deteccion-local')).json();
   if(document.getElementById('rg-atipo').value!==t) return;   // cambio de accion mientras cargaba
   if(d.irtab){ c.innerHTML='<p class="info" style="color:var(--aviso)">GPIO25 esta en uso por el emisor IR. Desactiva la pestana IR en Ajustes &gt; Interfaz para liberarlo.</p>'; }
   else { c.innerHTML='<select id="a-val" style="padding:6px"><option value="on">Encender (ALTO)</option><option value="off">Apagar (BAJO)</option><option value="toggle">Alternar</option></select><p class="info" style="margin-top:6px">Salida digital de 3,3 V en GPIO25. Util para disparar un modulo de rele o similar. Solo disponible con la pestana IR desactivada. No uses GPIO25 ademas como disparador de pin (debe ser entrada O salida, no ambas).</p>'; }
  }
  else if(t==='LORA'){
   c.innerHTML='Cargando nodos...';
   let peers=[]; try{ const id=await (await fetch('/api/identidad')).json(); peers=id.peers||[]; }catch(e){}
   if(document.getElementById('rg-atipo').value!==t) return;   // cambio de accion mientras cargaba
   const opts = peers.length ? peers.map(p=>'<option value="'+esc(p)+'">'+esc(p)+'</option>').join('') : '<option value="">(sin nodos registradas)</option>';
   c.innerHTML='<select id="a-dest" style="width:45%;padding:6px">'+opts+'</select> <input id="a-cmd" style="width:45%;padding:6px" placeholder="Comando"> <input id="a-arg" style="width:90%;padding:6px;margin-top:4px" placeholder="Argumento (opcional)">';
  }
  else if(t==='NOTIFICAR') c.innerHTML='<input id="a-notif" maxlength="100" style="width:90%;padding:6px" placeholder="Texto de la notificacion (ej: Incendio en el aula)">';
  else if(t==='REINICIAR') c.innerHTML='<p class="info" style="color:var(--aviso)">Solo funciona si el disparador es un comando LoRa. Reinicia el nodo que recibe el comando.</p>';
  else if(t==='ALARMA_SONAR') c.innerHTML='<p class="info">Hace sonar la alarma de incendio (buzzer, pantalla, aviso remoto).</p>';
  else if(t==='ALARMA_RESET') c.innerHTML='<p class="info">Silencia y resetea la alarma de incendio (equivale al boton "Silenciar / Resetear").</p>';
  else if(t==='FORZAR_AP') c.innerHTML='<p class="info" style="color:var(--aviso)">Fuerza el modo AP (punto de acceso propio del nodo) y la reinicia. Sirve para recuperar el acceso. Atencion: corta la conexion WiFi actual.</p>';
  else if(t==='WIFI') c.innerHTML='<select id="a-val" style="padding:6px"><option value="sta">Solo WiFi (STA)</option><option value="apsta">WiFi + punto de acceso (STA+AP)</option></select><p class="info" style="margin-top:6px">Cambia el modo en caliente (sin reiniciar) y mantiene la conexion WiFi. Util para programar STA+AP en un horario y solo WiFi fuera de el (ahorra algo de energia). Sin efecto si el nodo esta en modo AP puro. <b>Ojo:</b> si entras por el AP propio del nodo (no por tu red WiFi), "Solo WiFi (STA)" te deja sin esa via hasta el proximo cambio a STA+AP o un reinicio.</p>';
  else c.innerHTML='';   // cualquier accion sin campos: limpiar
  }
 async function cargarBotonesDev(){
  const id=document.getElementById('a-dev').value;
  const cont=document.getElementById('a-botones');
  if(!id){ cont.innerHTML=''; return; }
  const d=await (await fetch('/api/device?id='+encodeURIComponent(id))).json();
  const esAC = d.tipo==='AC';
  let nombres = esAC ? ['Power','Temp +','Temp -','Modo','Ventilador','Swing V','Swing H','Turbo','Quiet','Clean','Luz'] : (d.botones||[]);
  let h='<select id="a-boton"'+(esAC?' onchange="acEstadoManualUI()"':'')+' style="width:90%;padding:6px"><option value="">-- boton --</option>';
  nombres.forEach(n=>h+='<option value="'+n+'">'+n+'</option>');
  if(esAC) h+='<option value="__MANUAL__">&gt; Ingresar Estado Manualmente &lt;</option>';
  h+='</select>';
  if(esAC) h+='<div id="a-estado-wrap" style="display:none;margin-top:6px">'+
    '<input id="a-estado-manual" style="width:90%;padding:6px" placeholder="Estado: on | 20C | frio | fan auto">'+
    '<p class="info" style="margin-top:4px">Copia el estado que figura en la lista de dispositivos y editalo. Formato: <b>power | NNC | modo | fan X</b> &mdash; power=on/off, NN=16-30, modo=frio/calor/seco/vent/auto, fan=auto/bajo/medio/alto.</p></div>';
  cont.innerHTML=h;
 }
 function acEstadoManualUI(){
  const b=document.getElementById('a-boton'); const w=document.getElementById('a-estado-wrap');
  if(b&&w) w.style.display=(b.value==='__MANUAL__')?'block':'none';
 }
 // Valida y normaliza un estado manual de aire. Devuelve {ok,msg} o {ok:true,norm}.
 function validarEstadoAire(s){
  let t=(s||'').trim();
  if(t.toLowerCase().indexOf('estado:')===0) t=t.slice(7).trim();
  const parts=t.split('|');
  if(parts.length!==4) return {ok:false,msg:'use: power | NNC | modo | fan X'};
  const pw=parts[0].trim().toLowerCase();
  const tp=parts[1].trim().replace(/[cC]/g,'').trim();
  const md=parts[2].trim().toLowerCase();
  const fn=parts[3].trim().toLowerCase().replace(/^fan\s*/,'');
  if(pw!=='on'&&pw!=='off') return {ok:false,msg:'power debe ser on u off'};
  if(!/^[0-9]+$/.test(tp)) return {ok:false,msg:'temperatura invalida'};
  const tpn=parseInt(tp,10); if(tpn<16||tpn>30) return {ok:false,msg:'temperatura fuera de 16-30'};
  if(['frio','calor','seco','vent','auto'].indexOf(md)<0) return {ok:false,msg:'modo invalido'};
  if(['auto','bajo','medio','alto'].indexOf(fn)<0) return {ok:false,msg:'ventilador invalido'};
  return {ok:true,norm:pw+' | '+tpn+'C | '+md+' | fan '+fn};
 }
 // Prueba directa del rele desde el editor de reglas (no guarda la regla)
 async function probarRele(v){
  const res=document.getElementById('rele-test-res');
  if(res) res.textContent='probando...';
  try{
   const r=await (await fetch('/api/rele-test?v='+v)).json();
   if(res) res.textContent = r.ok ? ('rele -> '+v) : ('error: '+(r.msg||''));
  }catch(e){ if(res) res.textContent='error: '+e; }
 }
 // Muestra/oculta los campos del temporizador segun la opcion elegida en Accionar rele
 function releTimerUI(){ var v=document.getElementById('a-val'); var t=document.getElementById('a-timer'); if(v&&t) t.style.display=(v.value==='timer')?'block':'none'; }
 // Cambia el tema al instante y lo guarda en el nodo
 function actualizarFavicon(){
  try{
   var c=getComputedStyle(document.body).getPropertyValue('--accent').trim()||'#0f3460';
   var svg="<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 32 32'><rect width='32' height='32' rx='6' fill='"+c+"'/><text x='16' y='24' font-size='22' font-family='monospace' font-weight='bold' text-anchor='middle' fill='#ffffff'>J</text></svg>";
   var lk=document.querySelector("link[rel='icon']"); if(lk) lk.href="data:image/svg+xml,"+svg.replace(/#/g,'%23');
  }catch(e){}
 }
 async function cambiarTema(t){
  document.body.dataset.theme=t;
  actualizarFavicon();
  try{ await fetch('/api/set-tema?t='+encodeURIComponent(t)); }catch(e){}
 }
 // Arma los parametros y guarda
 async function guardarRegla(){
  const nombre=document.getElementById('rg-nombre').value.trim();
  if(!nombre){ alert('Poné un nombre'); return; }
  const dtipo=document.getElementById('rg-dtipo').value;
  const atipo=document.getElementById('rg-atipo').value;
  let dparam='', aparam='';
  // Disparador
  if(dtipo==='HORA'){ dparam=document.getElementById('d-hora').value; if(!dparam){alert('Elegí la hora');return;} }
  else if(dtipo==='FECHA'){ const f=document.getElementById('d-fecha').value, h=document.getElementById('d-fhora').value; if(!f||!h){alert('Elegí fecha y hora');return;} dparam=f+' '+h; }
  else if(dtipo==='TEMP'){ const comp=document.getElementById('d-comp').value.replace('&gt;','>').replace('&lt;','<'); const v=document.getElementById('d-valor').value; if(!v){alert('Poné el valor');return;} dparam=comp+'|'+v; }
  else if(dtipo==='HUMO'){ const comp=document.getElementById('d-comp').value.replace('&gt;','>').replace('&lt;','<'); const v=document.getElementById('d-valor').value; if(v===''){alert('Poné el valor de humo');return;} dparam=comp+'|'+parseInt(v,10); }
  else if(dtipo==='PERIODICO'){ const m=document.getElementById('d-min').value; if(!m||!/^[0-9]+$/.test(m)||parseInt(m)<1){alert('Poné los minutos (entero mayor a 0)');return;} dparam=String(parseInt(m,10)); }
  else if(dtipo==='ARRANQUE'){ dparam='si'; }
  else if(dtipo==='LORA'){ dparam=document.getElementById('d-cmd').value.trim(); if(!dparam){alert('Poné el nombre del comando');return;} }
  else if(dtipo==='ALARMA'){ dparam=document.getElementById('d-alarma').value; }
  else if(dtipo==='PIN'){ const pin=document.getElementById('d-pin').value; const modo=document.getElementById('d-pinmodo').value; let cd=document.getElementById('d-pincd').value.trim(); if(cd===''){cd='0';} if(!/^[0-9]+$/.test(cd)){alert('El bloqueo debe ser un numero entero de minutos (0 = sin bloqueo)');return;} dparam=pin+'|'+modo+'|'+parseInt(cd,10); }
  // Accion
  if(atipo==='IR'){ const dev=document.getElementById('a-dev').value; const btn=document.getElementById('a-boton')?document.getElementById('a-boton').value:''; if(!dev||!btn){alert('Elegí dispositivo y botón');return;}
   if(btn==='__MANUAL__'){ const est=(document.getElementById('a-estado-manual')||{}).value||''; const v=validarEstadoAire(est); if(!v.ok){ alert('Estado manual invalido: '+v.msg); return; } aparam=dev+'~@EST@'+v.norm; }
   else { aparam=dev+'~'+btn; } }
  else if(atipo==='ALARMA'){ aparam=document.getElementById('a-val').value; }
  else if(atipo==='RELE'){
   const v=document.getElementById('a-val').value;
   if(v==='timer'){
    const est=document.getElementById('a-timer-est').value;
    const min=document.getElementById('a-timer-min').value;
    if(!min || !/^[0-9]+$/.test(min) || parseInt(min)<1){ alert('Poné los minutos del temporizador (entero mayor a 0)'); return; }
    aparam='timer|'+est+'|'+parseInt(min);
   } else { aparam=v; }
  }
  else if(atipo==='SALIDA25'){ const sv=document.getElementById('a-val'); if(!sv){alert('GPIO25 no esta disponible (pestana IR activa)');return;} aparam=sv.value; }
  else if(atipo==='LORA'){ const dest=document.getElementById('a-dest').value.trim(), cmd=document.getElementById('a-cmd').value.trim(), arg=document.getElementById('a-arg').value.trim(); if(!dest||!cmd){alert('Poné destino y comando');return;} aparam=dest+'~'+cmd+'~'+arg; }
  else if(atipo==='NOTIFICAR'){ aparam=document.getElementById('a-notif').value.trim(); if(!aparam){alert('Escribí el texto de la notificación');return;} }
  else if(atipo==='REINICIAR'){ aparam='si'; }
  else if(atipo==='ALARMA_RESET'){ aparam='si'; }
  else if(atipo==='FORZAR_AP'){ aparam='si'; }
  else if(atipo==='WIFI'){ aparam=document.getElementById('a-val').value; }

  let url='/api/regla-crear?nombre='+encodeURIComponent(nombre)+'&dtipo='+dtipo+'&dparam='+encodeURIComponent(dparam)+'&atipo='+atipo+'&aparam='+encodeURIComponent(aparam);
  url+='&op='+document.getElementById('rg-op').value;
  url+='&sinsd='+(reglaSinSD?'1':'0');
  url+='&evento='+(document.getElementById('rg-evento').checked?'1':'0');
  if(editandoId) url+='&editid='+encodeURIComponent(editandoId);
  // Validar y agregar condiciones
  for(let i=0;i<condiciones.length;i++){
   const cn=condiciones[i];
   if(cn.tipo==='TEMP' && !cn.p2){ alert('Completá el valor de la condicion de temperatura'); return; }
   if(cn.tipo==='VENTANA_HORARIA' && (!cn.p1||!cn.p2)){ alert('Completá las horas de inicio y fin de la ventana horaria'); return; }
   if(cn.tipo==='DIA_SEMANA' && (!cn.p1 || cn.p1.indexOf('1')<0)){ alert('Elegí al menos un día de la semana'); return; }
   if(cn.tipo==='RANGO_FECHA' && (!cn.p1||!cn.p2)){ alert('Completá las fechas del rango'); return; }
   const condStr=cn.tipo+'|'+cn.p1+'|'+cn.p2+'|'+(cn.negada?'1':'0');
   url+='&cond'+i+'='+encodeURIComponent(condStr);
  }
  // El borrado de la regla vieja (en edicion) lo hace el servidor DESPUES de validar,
  // para no perderla si se rechaza por el tope de reglas en memoria interna.
  const res=await (await fetch(url)).json();
  if(res.ok){ alert(editandoId?'Regla actualizada':'Regla creada'); editandoId=null; ocultarFormRegla(); }
  else if(res.code==='MAXSINSD'){ alert('Solo pueden fijarse hasta 3 reglas en memoria interna'); }
  else if(res.code==='NEEDSINSD'){ alert('Sin microSD solo se pueden guardar reglas marcadas "Disponible sin SD: ON" (hasta 3). Activalo y volve a guardar.'); }
  else alert('No se pudo: '+(res.msg||''));
 }
  let ordenReglas=0;  // 0=alfabetico, 1=mas nuevo primero, 2=mas viejo primero
  const ORDEN_REGLAS_ETIQ=['Alfabetico','Mas nuevo','Mas viejo'];
  function cambiarOrdenReglas(){
   ordenReglas=(ordenReglas+1)%3;
   const b=document.getElementById('btn-orden-reglas'); if(b) b.textContent='Orden: '+ORDEN_REGLAS_ETIQ[ordenReglas];
   cargarReglas();
  }
  async function cargarReglas(){
  const c=document.getElementById('reglas-lista'); c.innerHTML='Cargando...';
  try{
   const d=await (await fetch('/api/reglas')).json();
   if(d.error){ c.innerHTML='<p class="vacio">'+d.error+'</p>'; return; }
   if(!d.length){ c.innerHTML='<p class="vacio">No hay reglas. Toca "Crear regla".</p>'; return; }
   // Orden: activas (ON) arriba, inactivas (OFF) abajo; dentro de cada grupo, segun el modo elegido.
   d.sort((a,b)=>{
    if(!!b.activa!==!!a.activa) return (a.activa?0:1)-(b.activa?0:1);
    if(ordenReglas===1) return (b.seq||0)-(a.seq||0);
    if(ordenReglas===2) return (a.seq||0)-(b.seq||0);
    return a.nombre.localeCompare(b.nombre);
   });
   c.innerHTML='';
   let sepOff=false;
   d.forEach(r=>{
    if(!r.activa && !sepOff){ sepOff=true;
     if(c.children.length>0){ const s=document.createElement('p'); s.className='info'; s.style.cssText='margin:14px 0 4px;opacity:.75;border-top:1px solid var(--accent2);padding-top:8px'; s.textContent='Desactivadas'; c.appendChild(s); }
    }
    const box=document.createElement('div');
    box.style.cssText='background:var(--card);border:1px solid var(--accent);border-radius:8px;padding:12px;margin:8px 0';
    box.innerHTML=
     '<div style="display:flex;justify-content:space-between;align-items:center">'+
      '<b style="color:'+(r.activa?'var(--ok)':'var(--muted)')+'">'+esc(r.nombre)+'</b>'+
      '<div style="display:flex;gap:6px;flex-shrink:0">'+
       '<button class="ajustes-btn" style="margin:0;background:'+(r.activa?'var(--ok)':'var(--danger)')+'" onclick="toggleRegla(\''+r.id+'\','+(r.activa?0:1)+')">'+(r.activa?'ON':'OFF')+'</button>'+
       '<button class="ajustes-btn" style="margin:0;background:var(--accent2)" onclick="editarRegla(\''+r.id+'\')">Editar</button>'+
       '<button class="ajustes-btn" style="margin:0;background:var(--danger)" onclick="eliminarRegla(\''+r.id+'\',\''+escJ(r.nombre)+'\')">X</button>'+
      '</div>'+
     '</div>'+
     '<p class="info" style="margin:6px 0 0">Disparador: '+esc(r.disp)+'</p>'+
     (r.cond>0?'<p class="info" style="margin:2px 0 0">'+r.cond+' condicion(es) ['+r.op+']</p>':'')+
     '<p class="info" style="margin:2px 0 0">Accion: '+esc(r.accion)+'</p>';
    c.appendChild(box);
   });
  }catch(e){ c.innerHTML='Error: '+e; }
 }
 async function toggleRegla(id,activa){
  const r=await (await fetch('/api/regla-toggle?id='+encodeURIComponent(id)+'&activa='+activa)).json();
  if(r.ok) cargarReglas(); else alert('No se pudo: '+(r.msg||''));
 }
 async function eliminarRegla(id,nombre){
  if(!confirm('Eliminar la regla "'+nombre+'"?')) return;
  const r=await (await fetch('/api/regla-eliminar?id='+encodeURIComponent(id))).json();
  if(r.ok) cargarReglas(); else alert('No se pudo: '+(r.msg||''));
 }
 let editandoId=null;   // null=creando, o el id de la regla que se edita

 async function editarRegla(id){
  const d=await (await fetch('/api/regla-detalle?id='+encodeURIComponent(id))).json();
  if(d.error){ alert('No se pudo cargar: '+d.error); return; }
  editandoId=id;   // marcamos que estamos editando
  reglaSinSD=!!d.sinsd; renderSinSDBtn();
  { const ev=document.getElementById('rg-evento'); if(ev) ev.checked=!!d.evento; }
  // Abrir el formulario
  document.getElementById('autom-lista-vista').style.display='none';
  document.getElementById('autom-form-vista').style.display='block';
  // Precargar nombre
  document.getElementById('rg-nombre').value=d.nombre;
  // Precargar disparador
  document.getElementById('rg-dtipo').value=d.dtipo;
  actualizarCamposDisp();
  precargarDisparador(d.dtipo, d.dparam);
  // Precargar operador
  document.getElementById('rg-op').value=d.op;
  // Precargar condiciones
  condiciones = d.cond.map(c=>({tipo:c.tipo, p1:c.p1, p2:c.p2, negada:c.negada}));
  renderCondiciones();
  // Precargar accion
  document.getElementById('rg-atipo').value=d.atipo;
  await actualizarCamposAcc();
  await precargarAccion(d.atipo, d.aparam);
 }
 // Rellena los campos del disparador segun el valor guardado
 function precargarDisparador(tipo, param){
  if(tipo==='HORA'){ document.getElementById('d-hora').value=param; }
  else if(tipo==='FECHA'){ const p=param.split(' '); if(document.getElementById('d-fecha')){document.getElementById('d-fecha').value=p[0]; document.getElementById('d-fhora').value=p[1]||'';} }
  else if(tipo==='TEMP'){ const b=param.indexOf('|'); document.getElementById('d-comp').value=param.substring(0,b); document.getElementById('d-valor').value=param.substring(b+1); }
  else if(tipo==='HUMO'){ const b=param.indexOf('|'); document.getElementById('d-comp').value=param.substring(0,b); document.getElementById('d-valor').value=param.substring(b+1); }
  else if(tipo==='PERIODICO'){ if(document.getElementById('d-min')) document.getElementById('d-min').value=param; }
  else if(tipo==='ARRANQUE'){ /* sin campos que precargar */ }
  else if(tipo==='LORA'){ document.getElementById('d-cmd').value=param; }
  else if(tipo==='ALARMA'){ if(document.getElementById('d-alarma')) document.getElementById('d-alarma').value=param; }
  else if(tipo==='PIN'){ const p=param.split('|'); setTimeout(()=>{ const dp=document.getElementById('d-pin'); const dm=document.getElementById('d-pinmodo'); const dc=document.getElementById('d-pincd'); if(dp) dp.value=p[0]; if(dm) dm.value=p[1]||'NA'; if(dc) dc.value=(p[2]!==undefined?p[2]:'0'); },300); }
 }
 // Rellena los campos de la accion segun el valor guardado
 async function precargarAccion(tipo, param){
  if(tipo==='IR'){
   const sep=param.indexOf('~'); const dev=param.substring(0,sep), btn=param.substring(sep+1);
   document.getElementById('a-dev').value=dev;
   await cargarBotonesDev();
   if(btn.indexOf('@EST@')===0){
    const est=btn.substring(5);
    const bsel=document.getElementById('a-boton'); if(bsel) bsel.value='__MANUAL__';
    acEstadoManualUI();
    const ef=document.getElementById('a-estado-manual'); if(ef) ef.value=est;
   } else {
    if(document.getElementById('a-boton')) document.getElementById('a-boton').value=btn;
   }
  }
  else if(tipo==='ALARMA'){ if(document.getElementById('a-val')) document.getElementById('a-val').value=param; }
  else if(tipo==='WIFI'){ if(document.getElementById('a-val')) document.getElementById('a-val').value=param; }
  else if(tipo==='RELE'){ setTimeout(()=>{ const av=document.getElementById('a-val'); if(!av) return;
    if(param.indexOf('timer|')===0){ const p=param.split('|'); av.value='timer'; releTimerUI();
      const e=document.getElementById('a-timer-est'), m=document.getElementById('a-timer-min'); if(e)e.value=p[1]||'on'; if(m)m.value=p[2]||''; }
    else { av.value=param; releTimerUI(); } },300); }
  else if(tipo==='LORA'){ const p=param.split('~'); const ad=document.getElementById('a-dest');
    if(ad){
      // si el destino guardado ya no esta registrado, lo agregamos para no perderlo
      if(p[0] && ![...ad.options].some(o=>o.value===p[0])) ad.add(new Option(p[0]+' (no registrada)', p[0]));
      ad.value=p[0]||'';
    }
    if(document.getElementById('a-cmd')) document.getElementById('a-cmd').value=p[1]||'';
    if(document.getElementById('a-arg')) document.getElementById('a-arg').value=p[2]||''; }
  else if(tipo==='NOTIFICAR'){ if(document.getElementById('a-notif')) document.getElementById('a-notif').value=param; }
 }
 async function cargarBarra(){
  try{
   const d=await (await fetch('/api/barra-estado')).json();
   // Izquierda: ID (en negrita) | Fecha | (chip Sin SD si no hay)
   let izq='<span class="barra-item"><b>'+d.id+'</b></span>'+
           '<span class="barra-item">'+d.fecha+'</span>';
   document.getElementById('barra-izq').innerHTML=izq;
   // Derecha: WiFi (color segun señal) | SinSD (si aplica) | Alarma | MSG
   let der='';
   // WiFi con color segun señal
   let colorWifi='chip-rojo';
   if(d.wifi==='AP') colorWifi='chip-verde';
   else {
    const pct=parseInt(d.wifi);
    if(pct>=75) colorWifi='chip-verde';
    else if(pct>=50) colorWifi='chip-naranja';
    else colorWifi='chip-rojo';
   }
   der+='<span class="chip '+colorWifi+'">WiFi '+d.wifi+'</span>';
   // AP+STA (chip azul, solo cuando el modo simultaneo esta activo)
   if(d.apsta) der+='<span class="chip chip-azul">AP+STA</span>';
   // Sin SD (chip rojo, solo si no hay SD)
   if(!d.sd) der+='<span class="chip chip-rojo">Sin SD</span>';
   else if(d.sd_ajena) der+='<span class="chip chip-naranja">SD ajena</span>';
   // Alarma
   let colorAlarma = d.alarma==='vigilando'?'chip-verde':d.alarma==='off'?'chip-amarillo':d.alarma==='alarma'?'chip-rojo':'chip-gris';
   let txtAlarma = d.alarma==='alarma'?'ALARMA':'Alarma';
   der+='<span class="chip '+colorAlarma+'">'+txtAlarma+'</span>';
   // MSG (solo si hay)
   if(d.msgs>0) der+='<span class="chip chip-msg">'+d.msgs+' MSG</span>';
   document.getElementById('barra-der').innerHTML=der;
   ajustarFuenteBarra();
  }catch(e){ /* silencioso */ }
 }
 function ajustarFuenteBarra(){
  const barra=document.getElementById('barra');
  barra.style.fontSize='13px';
  // Si el contenido desborda, bajamos la fuente gradualmente
  let size=13;
  while(barra.scrollWidth > barra.clientWidth && size>9){
   size--; barra.style.fontSize=size+'px';
  }
 }
 // Refresco cada 4s
 setInterval(cargarBarra, 4000);
 // Cargar al inicio
 cargarBarra();
 cargarAlarma(); iniciarRefrescoAlarma();
 // Titulo de la pestana del navegador con el ID de red, y version de firmware en el pie de Ajustes
 (async()=>{ try{
   const d=await (await fetch('/api/identidad')).json();
   document.title = (d.mi_id && d.mi_id.length ? d.mi_id+' - ' : '')+'Domotica SNPP';
   const fw=document.getElementById('fw-footer');
   if(fw) fw.textContent='Desarrollado por Jamil Messelmani Gomez - Ver.: '+(d.version||'');
   if(d.tema){ document.body.dataset.theme=d.tema; const ts=document.getElementById('aj-tema'); if(ts) ts.value=d.tema; }
   actualizarFavicon();
   const ti=document.getElementById('tab-ir'); if(ti) ti.style.display=d.irtab?'':'none';
   const ib=document.getElementById('irtab-btn'); if(ib){ ib.textContent=d.irtab?'Pestana IR: ON':'Pestana IR: OFF'; ib.style.background=d.irtab?'var(--ok)':'var(--danger)'; }
 }catch(e){} })();

  async function cargarSistemaUso(){
   try{
    const d=await (await fetch('/api/sistema-uso')).json();
    document.getElementById('sys-uso').textContent='RAM: '+d.ram+'% | ROM: '+d.rom+'% | SD: '+d.sd+' | Encendida: '+d.uptime;
   }catch(e){ document.getElementById('sys-uso').textContent='Uso del sistema: no disponible'; }
  }
  async function cargarLog(){
  try{
   const est=await (await fetch('/api/log-estado')).json();
   const btn=document.getElementById('log-toggle-btn');
   btn.textContent = est.activo ? 'Registro: ON' : 'Registro: OFF';
   btn.style.background = est.activo ? 'var(--ok)' : 'var(--danger)';
   const db=document.getElementById('debug-toggle-btn');
   if(db){ db.textContent = est.debug ? 'Monitor serie: ON' : 'Monitor serie: OFF'; db.style.background = est.debug ? 'var(--ok)' : 'var(--danger)'; }
   document.getElementById('log-info').textContent = est.sd ? 'Guardando en microSD' : 'Sin SD: solo ultimas 30 lineas en RAM';
   const txt=await (await fetch('/api/log')).text();
   const caja=document.getElementById('log-caja');
   // Colorear por nivel
   const lineas=txt.split('\n');
   let html='';
   lineas.forEach(l=>{
    let color='var(--info)';
    if(l.indexOf('[ERROR]')>=0) color='var(--hi)';
    else if(l.indexOf('[WARN]')>=0) color='var(--warn)';
    else if(l.indexOf('[INFO]')>=0) color='var(--ok)';
    html+='<div style="color:'+color+'">'+l.replace(/</g,'&lt;')+'</div>';
   });
   caja.innerHTML=html;
   caja.scrollTop=caja.scrollHeight;
  }catch(e){ document.getElementById('log-caja').textContent='Error: '+e; }
 }
 async function toggleLog(){
  const r=await (await fetch('/api/log-toggle')).json();
  if(r.ok) cargarLog();
 }
 async function toggleDebug(){
  const r=await (await fetch('/api/debug-toggle')).json();
  if(r.ok) cargarLog();
 }
 function descargarLog(){ window.location='/api/log-descargar'; }
 // Tablero de pines: layout estatico (se arma una vez); del servidor solo
 // llegan los estados dinamicos (JSON chico), que se aplican como colores.
 const DIAG_L=[['36','Humo','dyn','dg-humo'],['39','PIR/Autom','aut'],['RST','Reset','na'],
  ['34','IR RX','dyn','dg-34','lb-34'],['35','Llama','dyn','dg-llama'],['14','SD SCK','bus'],
  ['12','Rele','dyn','dg-rele'],['13','Buzzer/SD','bus'],['15','SD MOSI','bus'],
  ['2','SD MISO','bus'],['0','BOOT','na'],['4','Temp','dyn','dg-temp'],['25','IR TX','dyn','dg-25','lb-25']];
 const DIAG_R=[['21','I2C SDA','bus'],['1','UART TX','bus'],['3','UART RX','bus'],['22','I2C SCL','bus'],
  ['23','LoRa RST','bus'],['19','LoRa MISO','bus'],['L2','LoRa SCK','bus'],['L1','LoRa CS','bus'],
  ['26','LoRa DIO0','bus'],['G','GND','na'],['3V3','3.3V','na'],['G','GND','na'],['5V','5V','na']];
 function diagRowHTML(p,lado){
  const n=p[0],fn=p[1],cls=p[2],id=p[3],lbl=p[4];
  const dot='<span class="dg-dot '+(cls==='dyn'?'off':cls)+'"'+(id?' id="'+id+'"':'')+'></span>';
  const num='<span class="num">'+n+'</span>';
  const fnsp='<span class="fn"'+(lbl?' id="'+lbl+'"':'')+'>'+fn+'</span>';
  return '<div class="pinrow">'+(lado==='L'?(fnsp+dot+num):(num+dot+fnsp))+'</div>';
 }
 let diagHecho=false;
 function construirTablero(){
  if(diagHecho) return;
  let L='',R='';
  DIAG_L.forEach(p=>L+=diagRowHTML(p,'L'));
  DIAG_R.forEach(p=>R+=diagRowHTML(p,'R'));
  document.getElementById('diag-board').innerHTML=
   '<div class="diag-top">[ ANTENA ]</div>'+
   '<div class="diag-rowarea"><div class="diag-col diag-left">'+L+'</div>'+
   '<div class="diag-pcb">TTGO<br>LoRa32<br><small>433 MHz</small></div>'+
   '<div class="diag-col diag-right">'+R+'</div></div>'+
   '<div class="diag-bot">[ USB ]</div>';
  diagHecho=true;
 }
 function dgSet(id,st){ const el=document.getElementById(id); if(el) el.className='dg-dot '+st; }
 async function cargarDiagrama(){
  construirTablero();
  try{
   const d=await (await fetch('/api/diagrama')).json();
   dgSet('dg-humo',d.humo); dgSet('dg-temp',d.temp);
   dgSet('dg-rele',d.rele); dgSet('dg-llama',d.llama);
   const irc=d.ir?'ir':'aut';
   dgSet('dg-34',irc); dgSet('dg-25',irc);
   const l34=document.getElementById('lb-34'); if(l34) l34.textContent=d.ir?'IR RX':'Autom';
   const l25=document.getElementById('lb-25'); if(l25) l25.textContent=d.ir?'IR TX':'Autom';
  }catch(e){}
 }
 let diagVivoTimer=null;
 async function tickDiagVivo(){
  try{
   const d=await (await fetch('/api/diag-vivo')).json();
   const box=document.getElementById('diag-vivo'); if(!box) return;
   const fila=(n,v)=>'<div style="display:flex;justify-content:space-between;border-bottom:1px solid var(--accent2);padding:4px 2px"><span>'+n+'</span><b>'+v+'</b></div>';
   box.innerHTML =
    fila('Humo (GPIO36)', d.humo===null?'sin muestreo':d.humo)+
    fila('Temperatura (GPIO4)', d.temp===null?'deteccion OFF':(d.temp+' &deg;C'))+
    fila('Llama (GPIO35)', d.llama?'1 (detecta)':'0')+
    fila('Rele (GPIO12)', d.rele?'ON':'OFF')+
    fila('Salida GPIO25', d.g25?'ALTO':'BAJO');
  }catch(e){}
 }
 function toggleEnVivo(){
  if(diagVivoTimer){ pararDiagVivo(); return; }
  const b=document.getElementById('btn-envivo'); if(b){ b.textContent='Señales en vivo: ON'; b.style.background='var(--ok)'; }
  tickDiagVivo();
  diagVivoTimer=setInterval(tickDiagVivo,1000);
 }
 function pararDiagVivo(){
  if(diagVivoTimer){ clearInterval(diagVivoTimer); diagVivoTimer=null; }
  const b=document.getElementById('btn-envivo'); if(b){ b.textContent='Señales en vivo: OFF'; b.style.background=''; }
  const box=document.getElementById('diag-vivo'); if(box) box.innerHTML='';
 }

 document.querySelectorAll('.aj-sec').forEach(function(d){
  d.addEventListener('toggle',function(){
   if(this.open){ document.querySelectorAll('.aj-sec').forEach(function(o){ if(o!==d) o.open=false; }); }
  });
 });
</script></body></html>
)HTML";

// Shell del explorador de SD: HTML+CSS+JS servido tal cual desde PROGMEM (costo de RAM ~0).
// El navegador pide /api/sd-list (JSON, una pagina por vez), ordena/formatea esa pagina, la renderiza
// y navega con prev/next. El nodo ya no arma HTML ni ordena (eso era el cuello de RAM/CPU del explorador).
const char SD_SHELL[] PROGMEM = R"SDSH(
<!DOCTYPE html><html><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Explorador SD</title><style>
:root{--bg:#1a1a2e;--card:#16213e;--accent:#0f3460;--accent2:#533483;--hi:#e94560;--info:#9ad}
:root{--muted:#8a8a8a}
body[data-theme=contraste]{--bg:#000;--card:#0c0c0c;--accent:#1565c0;--accent2:#6a1b9a;--hi:#ffeb3b;--info:#fff}
body[data-theme=verde]{--bg:#0e1f17;--card:#13301f;--accent:#1b5e20;--accent2:#00695c;--hi:#26a69a;--info:#9fd8c0}
body[data-theme=ambar]{--bg:#241c10;--card:#392d14;--accent:#8a5a00;--accent2:#a15c00;--hi:#ffb300;--info:#e6cfa0}
body[data-theme=purpura]{--bg:#160c2e;--card:#231544;--accent:#4527a0;--accent2:#7b1fa2;--hi:#b388ff;--info:#cdb8ff}
body[data-theme=gris]{--bg:#1b1b1b;--card:#272727;--accent:#3d3d3d;--accent2:#555;--hi:#9e9e9e;--info:#cfcfcf}
body{font-family:sans-serif;background:var(--bg);color:#eee;margin:0;padding:12px}
a{color:var(--info);text-decoration:none}
.top{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:12px}
.btn{background:var(--accent);color:#fff;padding:8px 12px;border-radius:8px;border:none;cursor:pointer;font-size:1em}
.btn:disabled{opacity:.5}
.lista{display:grid;grid-template-columns:1fr;gap:6px}
@media(min-width:700px){.lista{grid-template-columns:1fr 1fr}}
.item{background:var(--card);border:1px solid var(--accent);border-radius:8px;padding:10px;display:flex;justify-content:space-between;align-items:center}
.carpeta{background:var(--accent);font-weight:bold;border-color:var(--accent2)}
.atras{background:var(--accent2);font-weight:bold;border-color:var(--hi)}
.meta{color:var(--muted);font-size:.82em}
</style></head><body>
<div class="top"><a href="/" class="btn">&larr; Volver al panel</a><span id="ruta"></span></div>
<div class="top"><button class="btn" id="ord">Orden: Nombre</button><span class="meta" id="pag"></span></div>
<div class="lista" id="lista">Cargando...</div>
<div class="top" id="pagctl"></div>
<script>
var qs=new URLSearchParams(location.search),path=qs.get("path")||"/",items=[],start=0,more=false,hist=[];
var sort=qs.get("sort")||"nombre"; if(!/^(nombre|tam|fecha|tipo)$/.test(sort))sort="nombre";  // valida el set: evita XSS por ?sort= reflejado en los href
function esc(s){return s.replace(/[&<>"]/g,function(c){return{"&":"&amp;","<":"&lt;",">":"&gt;","\"":"&quot;"}[c];});}
function fsize(b){return b<1024?b+" B":(b/1024).toFixed(1)+" KB";}
function ext(n){var d=n.lastIndexOf(".");return d>0?n.slice(d+1).toLowerCase():"";}
function ordenar(){items.sort(function(a,b){   // ordena la pagina actual (el nodo la manda en orden de directorio)
 if(a.d!=b.d)return b.d-a.d;
 if(sort=="tam")return a.s-b.s;
 if(sort=="fecha")return b.t-a.t;
 if(sort=="tipo"){var ea=ext(a.n),eb=ext(b.n);if(ea!=eb)return ea<eb?-1:1;}
 return a.n.toLowerCase()<b.n.toLowerCase()?-1:1;});}
function etiq(){return {nombre:"Nombre",tam:"Tamano",fecha:"Fecha",tipo:"Tipo"}[sort];}
function fileUrl(p){return "/sd-file?path="+encodeURIComponent(p);}
function dirUrl(p){return "/sd-explorer?path="+encodeURIComponent(p)+"&sort="+sort;}
function render(){
 document.getElementById("ord").textContent="Orden: "+etiq();
 document.getElementById("ruta").textContent="Ruta: "+path;
 var h="";
 if(path!="/"){var i=path.lastIndexOf("/"),padre=i<=0?"/":path.slice(0,i);
  h+="<div class='item atras'><a href='"+dirUrl(padre)+"'>&laquo; ... (Atras)</a></div>";}
 for(var k=0;k<items.length;k++){var it=items[k],full=(path=="/"?"/":path+"/")+it.n;
  if(it.d)h+="<div class='item carpeta'><a href='"+dirUrl(full)+"'>"+esc(it.n)+"/</a><span class='meta'>carpeta</span></div>";
  else h+="<div class='item'><a href='"+fileUrl(full)+"' target='_blank'>"+esc(it.n)+"</a><span class='meta'>"+fsize(it.s)+" &middot; <a href='"+fileUrl(full)+"&dl=1'>descargar</a></span></div>";}
 if(!items.length)h+="<div class='item'><span class='meta'>Carpeta vacia</span></div>";
 document.getElementById("lista").innerHTML=h;
 var multi=hist.length>0||more;
 document.getElementById("pag").textContent=multi?("Pagina "+(hist.length+1)+" (items "+(start+1)+"-"+(start+items.length)+", orden por pagina)"):(items.length+" items");
 var pc=document.getElementById("pagctl");pc.innerHTML="";
 if(multi){
  var a=document.createElement("button");a.className="btn";a.textContent="< Anterior";a.disabled=hist.length==0;a.onclick=function(){start=hist.pop();cargar();};
  var b=document.createElement("button");b.className="btn";b.textContent="Siguiente >";b.disabled=!more;b.onclick=function(){hist.push(start);start+=items.length;cargar();};
  pc.appendChild(a);pc.appendChild(b);}
}
document.getElementById("ord").onclick=function(){sort={nombre:"tam",tam:"fecha",fecha:"tipo",tipo:"nombre"}[sort];ordenar();render();};
function cargar(){
 document.getElementById("lista").textContent="Cargando...";
 fetch("/api/sd-list?path="+encodeURIComponent(path)+"&start="+start).then(function(r){return r.json();}).then(function(d){
  if(d.err){document.getElementById("lista").textContent="Error: "+d.err;document.getElementById("pagctl").innerHTML="";document.getElementById("pag").textContent="";return;}
  document.body.dataset.theme=d.theme||"";
  items=d.items||[];more=!!d.more;ordenar();render();
 }).catch(function(){document.getElementById("lista").textContent="Error de red";});
}
cargar();
</script></body></html>
)SDSH";

const char SCRIPT_PY[] PROGMEM = R"IRX42(
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
convertir_ir.py  -  Conversor de codigos IR al formato del firmware SNPP
==========================================================================

Convierte archivos de codigos infrarrojos de dos origenes populares al
formato de texto que entiende la funcion "Importar dispositivo" de la placa:

    nombre: TV Samsung Sala
    columnas: 3
    boton: Power | SAMSUNG | E0E040BF | 32
    boton: Vol+  | SAMSUNG | E0E0E01F | 32

Origenes soportados:
  1) Flipper Zero  (.ir, senales "parsed")   -> repo flipper-irdb y similares
  2) IRDB CSV      (.csv, probonopd/irdb)     -> functionname,protocol,device,subdevice,function

El HEX/BITS que genera es EXACTAMENTE el valor canonico de la libreria
IRremoteESP8266 (results.value / results.bits), que es lo que la placa
guarda cuando captura por recepcion y lo que luego emite con irsend.send().
Por eso un codigo importado se comporta igual que uno capturado en vivo.

Los encoders son un port fiel de las funciones encodeXXX() de IRremoteESP8266.
Ancla de verificacion: SAMSUNG addr 0x07 / cmd 0x02 -> E0E040BF (el ejemplo
de la propia ayuda del firmware).  Ver --selftest.

Uso tipico:
    python3 convertir_ir.py control.ir
    python3 convertir_ir.py tv_lg.csv --nombre "TV LG Sala" --columnas 3
    python3 convertir_ir.py *.ir -o dispositivos.txt
    python3 convertir_ir.py --selftest

No necesita librerias externas: solo Python 3.6+.
"""

import sys
import os
import csv
import argparse

# Protocolos que la placa sabe EMITIR (protoDeTexto en el firmware).
PROTOS_FIRMWARE = {"NEC", "SONY", "RC5", "RC6", "SAMSUNG", "PANASONIC",
                   "JVC", "SHARP", "LG", "DENON", "PIONEER"}

# Protocolos cuyo mapeo origen->address/command es directo y verificado.
# Los que no estan aca se emiten igual pero se marcan como "a verificar".
PROTOS_VERIFICADOS = {"NEC", "SONY", "RC5", "RC6", "SAMSUNG", "JVC", "SHARP"}


# ---------------------------------------------------------------------------
#  Utilidades de bits
# ---------------------------------------------------------------------------
def reverse_bits(v, n):
    """Invierte el orden de los n bits bajos de v (como reverseBits de la lib)."""
    r = 0
    for _ in range(n):
        r = (r << 1) | (v & 1)
        v >>= 1
    return r


def sum_nibbles(data, count):
    """Suma los 'count' nibbles bajos de data y devuelve el nibble bajo (nibbleonly)."""
    s = 0
    for _ in range(count):
        s += data & 0xF
        data >>= 4
    return s & 0xF


# ---------------------------------------------------------------------------
#  Encoders  (port fiel de IRremoteESP8266: devuelven (value, bits))
# ---------------------------------------------------------------------------
def enc_nec(address, command, force_ext=False):
    command &= 0xFF
    command = reverse_bits(command, 8)
    command = ((command << 8) + (command ^ 0xFF)) & 0xFFFF
    if force_ext or address > 0xFF:                 # NEC extendido
        address = reverse_bits(address & 0xFFFF, 16)
        return (((address << 16) + command) & 0xFFFFFFFF, 32)
    address = reverse_bits(address & 0xFF, 8)        # NEC normal
    return (((address << 24) + ((address ^ 0xFF) << 16) + command) & 0xFFFFFFFF, 32)


def enc_samsung(customer, command):
    revc = reverse_bits(customer & 0xFF, 8)
    revcmd = reverse_bits(command & 0xFF, 8)
    val = ((revcmd ^ 0xFF) | (revcmd << 8) | (revc << 16) | (revc << 24)) & 0xFFFFFFFF
    return (val, 32)


def enc_sony(nbits, command, address, extended=0):
    if nbits == 12:
        result = address & 0x1F
    elif nbits == 15:
        result = address & 0xFF
    elif nbits == 20:
        result = (address & 0x1F) | ((extended & 0xFF) << 5)
    else:
        raise ValueError("Sony solo admite 12, 15 o 20 bits")
    result = (result << 7) | (command & 0x7F)
    return (reverse_bits(result, nbits), nbits)


def enc_rc5(address, command, key_released=False):
    # kRC5Bits = 12
    return ((((1 if key_released else 0) << 11) | ((address & 0x1F) << 6) |
             (command & 0x3F)), 12)


def enc_rc5x(address, command, key_released=False):
    # kRC5XBits = 13 ; el bit alto es el 7mo bit del comando
    s2 = (command >> 6) & 1
    base, _ = enc_rc5(address, command, key_released)
    return (((s2 << 12) | base), 13)


def enc_rc6(address, command):
    # kRC6Mode0Bits = 20
    return ((((address & 0xFFF) << 8) | (command & 0xFF)), 20)


def enc_panasonic(device, subdevice, function, manufacturer=0x4004):
    # kPanasonicManufacturer = 0x4004 (el que usa la libreria para decodear PANASONIC)
    checksum = (device ^ subdevice ^ function) & 0xFF
    val = ((manufacturer << 32) | ((device & 0xFF) << 24) |
           ((subdevice & 0xFF) << 16) | ((function & 0xFF) << 8) | checksum)
    return (val, 48)


def enc_jvc(address, command):
    return (reverse_bits(((command & 0xFF) << 8) | (address & 0xFF), 16), 16)


def enc_sharp(address, command, expansion=1, check=0, msbfirst=False):
    # kSharpAddressBits=5, kSharpCommandBits=8, kSharpBits=15
    a = address & 0x1F
    c = command & 0xFF
    if not msbfirst:
        a = reverse_bits(a, 5)
        c = reverse_bits(c, 8)
    return (((a << 10) | (c << 2) | ((expansion & 1) << 1) | (check & 1)), 15)


def enc_denon(address, command):
    # Denon usa el frame de Sharp con el bit de expansion en 0.
    val, bits = enc_sharp(address, command, expansion=0, check=0)
    return (val, bits)


def enc_lg(address, command):
    # kLgBits = 28 ; checksum = nibble de la suma de nibbles del comando
    val = (((address & 0xFF) << 20) | ((command & 0xFFFF) << 4) |
           sum_nibbles(command & 0xFFFF, 4))
    return (val, 28)


def enc_pioneer(address, command):
    # Dos tramas NEC concatenadas (64 bits)
    hi, _ = enc_nec((address >> 8) & 0xFF, address & 0xFF)
    lo, _ = enc_nec((command >> 8) & 0xFF, command & 0xFF)
    return (((hi << 32) | lo), 64)


# ---------------------------------------------------------------------------
#  Resultado de convertir un boton
# ---------------------------------------------------------------------------
class Boton:
    __slots__ = ("nombre", "proto", "hexval", "bits", "verificado", "motivo")

    def __init__(self, nombre, proto, hexval, bits, verificado):
        self.nombre = nombre
        self.proto = proto
        self.hexval = hexval
        self.bits = bits
        self.verificado = verificado
        self.motivo = ""


def _ok(nombre, proto, value, bits):
    return Boton(nombre, proto, "%X" % value, bits,
                 proto in PROTOS_VERIFICADOS)


def _descartar(nombre, motivo):
    b = Boton(nombre, "", "", 0, False)
    b.motivo = motivo
    return b


def sanear_nombre(n):
    # El firmware separa el boton por '|', asi que el nombre no puede llevarlo.
    return (n or "").replace("|", "/").replace("\n", " ").replace("\r", " ").strip()


# ---------------------------------------------------------------------------
#  Parser Flipper Zero (.ir)
# ---------------------------------------------------------------------------
# Mapa protocolo Flipper -> funcion de armado (recibe address_int, command_int)
def _flipper_build(proto_flip, addr, cmd):
    p = proto_flip.lower()
    if p == "nec":
        return ("NEC", enc_nec(addr & 0xFF, cmd & 0xFF))
    if p in ("necext", "nec_ext"):
        return ("NEC", enc_nec(addr & 0xFFFF, cmd & 0xFF, force_ext=True))
    if p == "samsung32":
        return ("SAMSUNG", enc_samsung(addr & 0xFF, cmd & 0xFF))
    if p == "sirc":
        return ("SONY", enc_sony(12, cmd, addr))
    if p == "sirc15":
        return ("SONY", enc_sony(15, cmd, addr))
    if p == "sirc20":
        dev = addr & 0x1F
        ext = (addr >> 5) & 0xFF
        return ("SONY", enc_sony(20, cmd, dev, ext))
    if p == "rc5" or p == "rc5x":
        if cmd > 0x3F:
            return ("RC5", enc_rc5x(addr, cmd))
        return ("RC5", enc_rc5(addr, cmd))
    if p == "rc6":
        return ("RC6", enc_rc6(addr, cmd))
    return None  # protocolo no soportado


def _le_bytes_to_int(texto):
    """'04 00 00 00' -> 0x00000004 (little-endian)."""
    partes = texto.split()
    val = 0
    for i, h in enumerate(partes):
        val |= (int(h, 16) & 0xFF) << (8 * i)
    return val


def parse_flipper(texto):
    """Devuelve (nombre_dispositivo_sugerido, [Boton,...])."""
    botones = []
    registro = {}

    def cerrar(reg):
        if not reg:
            return
        nombre = sanear_nombre(reg.get("name", ""))
        if not nombre:
            return
        tipo = reg.get("type", "").lower()
        if tipo and tipo != "parsed":
            botones.append(_descartar(nombre, "senal '%s' (sin protocolo); la placa solo importa parsed" % tipo))
            return
        proto = reg.get("protocol", "")
        if not proto:
            botones.append(_descartar(nombre, "sin campo protocol"))
            return
        try:
            addr = _le_bytes_to_int(reg.get("address", "0"))
            cmd = _le_bytes_to_int(reg.get("command", "0"))
        except ValueError:
            botones.append(_descartar(nombre, "address/command ilegibles"))
            return
        res = _flipper_build(proto, addr, cmd)
        if res is None:
            botones.append(_descartar(nombre, "protocolo Flipper '%s' no emitible por la placa" % proto))
            return
        proto_fw, (value, bits) = res
        botones.append(_ok(nombre, proto_fw, value, bits))

    for linea in texto.splitlines():
        s = linea.strip()
        if s.startswith("#") or s == "":
            # separador de registro
            cerrar(registro)
            registro = {}
            continue
        if ":" in s:
            k, _, v = s.partition(":")
            k = k.strip().lower()
            v = v.strip()
            if k in ("filetype", "version"):
                continue
            if k == "name":
                # nuevo boton empieza con 'name'
                cerrar(registro)
                registro = {}
            registro[k] = v
    cerrar(registro)
    return botones


# ---------------------------------------------------------------------------
#  Parser IRDB CSV
# ---------------------------------------------------------------------------
def _irdb_build(proto_irdb, device, subdevice, function):
    p = proto_irdb.strip().lower()
    sub = subdevice if (subdevice is not None and subdevice >= 0) else None

    if p in ("nec1", "nec2", "nec"):
        if sub is None:
            return ("NEC", enc_nec(device, function))
        # NEC extendido con los dos bytes de direccion iguales == trama Samsung.
        # IRDB guarda los Samsung como NECx2 7,7; mismo valor pero la placa debe
        # emitirlo con el timing de Samsung (cabecera 4.5ms), no el de NEC (9ms).
        if sub == device:
            return ("SAMSUNG", enc_samsung(device, function))
        return ("NEC", enc_nec(device | (sub << 8), function, force_ext=True))
    if p in ("necx1", "necx2", "necx", "nec_x"):
        s = sub if sub is not None else 0
        if s == device:
            return ("SAMSUNG", enc_samsung(device, function))
        return ("NEC", enc_nec(device | (s << 8), function, force_ext=True))
    if p == "sony12":
        return ("SONY", enc_sony(12, function, device))
    if p == "sony15":
        return ("SONY", enc_sony(15, function, device))
    if p == "sony20":
        return ("SONY", enc_sony(20, function, device, sub or 0))
    if p == "rc5":
        if function > 0x3F:
            return ("RC5", enc_rc5x(device, function))
        return ("RC5", enc_rc5(device, function))
    if p in ("rc5x", "rc5-7f"):
        return ("RC5", enc_rc5x(device, function))
    if p in ("rc6", "rc6-6-20", "rc6-m0"):
        return ("RC6", enc_rc6(device, function))
    if p == "jvc":
        return ("JVC", enc_jvc(device, function))
    if p in ("sharp", "sharp2", "sharp{1}", "sharpdvd"):
        return ("SHARP", enc_sharp(device, function))
    if p in ("panasonic", "panasonic2", "panasonic_old"):
        return ("PANASONIC", enc_panasonic(device, sub or 0, function))
    if p in ("denon", "denon-k", "denon2", "denon1"):
        return ("DENON", enc_denon(device, function))
    if p in ("pioneer",):
        return ("PIONEER", enc_pioneer(device, function))
    return None


def parse_irdb_csv(texto):
    botones = []
    # IRDB usa cabecera: functionname,protocol,device,subdevice,function
    lector = csv.DictReader(texto.splitlines())
    campos = [c.lower() for c in (lector.fieldnames or [])]
    if "functionname" not in campos or "protocol" not in campos:
        raise ValueError("no parece un CSV de IRDB (faltan columnas functionname/protocol)")

    # Normalizamos el acceso sin importar mayusculas en la cabecera
    def g(fila, clave):
        for k in fila:
            if k and k.lower() == clave:
                return fila[k]
        return None

    for fila in lector:
        nombre = sanear_nombre(g(fila, "functionname") or "")
        if not nombre:
            continue
        proto = (g(fila, "protocol") or "").strip()
        try:
            device = int(g(fila, "device") or 0)
            sub_raw = g(fila, "subdevice")
            subdevice = int(sub_raw) if (sub_raw not in (None, "",) ) else -1
            function = int(g(fila, "function") or 0)
        except ValueError:
            botones.append(_descartar(nombre, "device/subdevice/function no numericos"))
            continue
        res = _irdb_build(proto, device, subdevice, function)
        if res is None:
            botones.append(_descartar(nombre, "protocolo IRDB '%s' no soportado por la placa" % proto))
            continue
        proto_fw, (value, bits) = res
        botones.append(_ok(nombre, proto_fw, value, bits))
    return botones


# ---------------------------------------------------------------------------
#  Deteccion de formato
# ---------------------------------------------------------------------------
def detectar_formato(ruta, texto):
    ext = os.path.splitext(ruta)[1].lower()
    if ext == ".ir":
        return "flipper"
    if ext == ".csv":
        return "irdb"
    cab = texto.lstrip()[:400].lower()
    if "filetype:" in cab or "type: parsed" in cab or "\nprotocol:" in ("\n" + cab):
        return "flipper"
    if "functionname" in cab and "protocol" in cab:
        return "irdb"
    # Ultimo recurso: si tiene comas y una cabecera CSV
    if "," in cab.splitlines()[0] if cab.splitlines() else False:
        return "irdb"
    return "flipper"


# ---------------------------------------------------------------------------
#  Armado del bloque del firmware
# ---------------------------------------------------------------------------
def construir_bloque(nombre_disp, botones, columnas):
    validos = [b for b in botones if b.hexval]
    lineas = []
    lineas.append("nombre: " + nombre_disp)
    lineas.append("columnas: " + str(columnas))
    for b in validos:
        lineas.append("boton: %s | %s | %s | %d" % (b.nombre, b.proto, b.hexval, b.bits))
    return "\n".join(lineas) + "\n"


def nombre_desde_archivo(ruta):
    base = os.path.splitext(os.path.basename(ruta))[0]
    return base.replace("_", " ").strip() or "Dispositivo"


# ---------------------------------------------------------------------------
#  Autotest  (anclas verificadas contra la libreria / ayuda del firmware)
# ---------------------------------------------------------------------------
def selftest():
    casos = []

    def chk(desc, got, value_hex, bits):
        v, b = got
        ok = ("%X" % v == value_hex) and (b == bits)
        casos.append((ok, desc, "%X/%d" % (v, b), "%s/%d" % (value_hex, bits)))

    # Ancla principal: ejemplo de la ayuda del firmware
    chk("SAMSUNG addr07 cmd02", enc_samsung(0x07, 0x02), "E0E040BF", 32)
    # Validacion estructural NEC: byte0=addr_rev, byte1=~addr_rev, byte2=cmd_rev, byte3=~cmd_rev
    v, _ = enc_nec(0x04, 0x08)
    b0 = (v >> 24) & 0xFF; b1 = (v >> 16) & 0xFF; b2 = (v >> 8) & 0xFF; b3 = v & 0xFF
    casos.append(((b0 == reverse_bits(0x04, 8) and b1 == (b0 ^ 0xFF)
                   and b2 == reverse_bits(0x08, 8) and b3 == (b2 ^ 0xFF)),
                  "NEC estructura addr04 cmd08", "%08X" % v, "ok"))
    # Sony 12: reversibilidad del armado
    v, bits = enc_sony(12, 0x15, 0x01)
    casos.append((bits == 12 and v == reverse_bits((0x01 << 7) | 0x15, 12),
                  "SONY12 addr01 cmd15", "%X/%d" % (v, bits), "ok"))
    # JVC: reversibilidad
    v, bits = enc_jvc(0x03, 0xC0)
    casos.append((bits == 16 and v == reverse_bits((0xC0 << 8) | 0x03, 16),
                  "JVC addr03 cmdC0", "%X/%d" % (v, bits), "ok"))
    # RC6 mode0 estructura
    v, bits = enc_rc6(0x00, 0x0C)
    casos.append((bits == 20 and v == 0x0C, "RC6 addr00 cmd0C", "%X/%d" % (v, bits), "C/20"))
    # RC5 estructura
    v, bits = enc_rc5(0x05, 0x35)
    casos.append((bits == 12 and v == (((0x05 & 0x1F) << 6) | (0x35 & 0x3F)),
                  "RC5 addr05 cmd35", "%X/%d" % (v, bits), "ok"))
    # Sharp estructura (5b addr rev, 8b cmd rev, exp=1)
    v, bits = enc_sharp(0x01, 0x40)
    esperado = (reverse_bits(0x01, 5) << 10) | (reverse_bits(0x40, 8) << 2) | (1 << 1) | 0
    casos.append((bits == 15 and v == esperado, "SHARP addr01 cmd40", "%X/%d" % (v, bits), "ok"))
    # Pioneer: dos NEC
    v, bits = enc_pioneer(0xA55A, 0x1CE3)
    hi, _ = enc_nec(0xA5, 0x5A); lo, _ = enc_nec(0x1C, 0xE3)
    casos.append((bits == 64 and v == ((hi << 32) | lo), "PIONEER pares", "%X/%d" % (v, bits), "ok"))
    # Samsung round-trip adicional (addr E0 ya probado); addr 0x07 cmd 0x47
    v, bits = enc_samsung(0x07, 0x47)
    casos.append((bits == 32 and ((v >> 24) & 0xFF) == 0xE0 and (v & 0xFF) == (reverse_bits(0x47,8) ^ 0xFF),
                  "SAMSUNG addr07 cmd47", "%X/%d" % (v, bits), "ok"))

    # Prueba de parser Flipper end-to-end contra el ejemplo del firmware
    flip = ("Filetype: IR signals file\nVersion: 1\n#\n"
            "name: Power\ntype: parsed\nprotocol: Samsung32\n"
            "address: 07 00 00 00\ncommand: 02 00 00 00\n#\n")
    bts = parse_flipper(flip)
    casos.append((len(bts) == 1 and bts[0].proto == "SAMSUNG" and bts[0].hexval == "E0E040BF"
                  and bts[0].bits == 32, "Flipper->SAMSUNG E0E040BF",
                  bts[0].hexval if bts else "-", "E0E040BF"))

    # Prueba de parser IRDB end-to-end (NEC)
    irdb = "functionname,protocol,device,subdevice,function\nKEY_POWER,NEC1,4,-1,8\n"
    bts = parse_irdb_csv(irdb)
    vnec, _ = enc_nec(4, 8)
    casos.append((len(bts) == 1 and bts[0].proto == "NEC" and bts[0].hexval == "%X" % vnec,
                  "IRDB NEC1 dev4 fn8", bts[0].hexval if bts else "-", "%X" % vnec))

    ok_total = all(c[0] for c in casos)
    print("=== AUTOTEST convertir_ir.py ===")
    for ok, desc, got, exp in casos:
        print("  [%s] %-28s got=%-14s esperado=%s" % ("OK " if ok else "FALLA", desc, got, exp))
    print("Resultado:", "TODO OK" if ok_total else "HAY FALLAS")
    return 0 if ok_total else 1


# ---------------------------------------------------------------------------
#  Programa principal
# ---------------------------------------------------------------------------
def procesar_archivo(ruta, nombre_forzado, columnas):
    with open(ruta, "r", encoding="utf-8", errors="replace") as f:
        texto = f.read()
    fmt = detectar_formato(ruta, texto)
    if fmt == "irdb":
        botones = parse_irdb_csv(texto)
    else:
        botones = parse_flipper(texto)
    nombre = nombre_forzado or nombre_desde_archivo(ruta)
    return fmt, nombre, botones


def main(argv=None):
    ap = argparse.ArgumentParser(
        description="Convierte codigos IR (Flipper .ir / IRDB .csv) al formato de importacion de la placa SNPP.")
    ap.add_argument("archivos", nargs="*", help="archivos .ir o .csv a convertir")
    ap.add_argument("-o", "--salida", help="archivo de salida (por defecto: pantalla)")
    ap.add_argument("-n", "--nombre", help="nombre del dispositivo (por defecto: nombre del archivo)")
    ap.add_argument("-c", "--columnas", type=int, default=3, help="columnas del control 2-4 (def. 3)")
    ap.add_argument("--selftest", action="store_true", help="corre las pruebas internas y sale")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest()

    if not args.archivos:
        ap.print_help()
        return 1

    columnas = args.columnas if 2 <= args.columnas <= 4 else 3
    bloques = []
    total_ok = 0
    total_desc = 0
    avisos_verificar = []
    descartes = []

    # Si hay un solo archivo, se permite --nombre; con varios, cada uno usa su nombre.
    nombre_forzado_global = args.nombre if len(args.archivos) == 1 else None

    for ruta in args.archivos:
        if not os.path.isfile(ruta):
            sys.stderr.write("AVISO: no existe '%s', se omite\n" % ruta)
            continue
        try:
            fmt, nombre, botones = procesar_archivo(ruta, nombre_forzado_global, columnas)
        except Exception as e:
            sys.stderr.write("AVISO: no se pudo procesar '%s': %s\n" % (ruta, e))
            continue

        validos = [b for b in botones if b.hexval]
        if not validos:
            sys.stderr.write("AVISO: '%s' no produjo botones validos\n" % ruta)
        else:
            bloques.append(construir_bloque(nombre, botones, columnas))
        total_ok += len(validos)

        for b in botones:
            if not b.hexval:
                total_desc += 1
                descartes.append("%s / %s: %s" % (nombre, b.nombre, b.motivo))
            elif not b.verificado:
                avisos_verificar.append("%s / %s (%s)" % (nombre, b.nombre, b.proto))

    salida_texto = "\n".join(bloques)

    if args.salida and salida_texto:
        with open(args.salida, "w", encoding="utf-8") as f:
            f.write(salida_texto)
        print("Escrito en: %s" % args.salida)
    elif salida_texto:
        sys.stdout.write(salida_texto)

    # Resumen por stderr para no ensuciar la salida pegable
    sys.stderr.write("\n--- Resumen ---\n")
    sys.stderr.write("Botones validos: %d\n" % total_ok)
    sys.stderr.write("Descartados:     %d\n" % total_desc)
    if avisos_verificar:
        sys.stderr.write("\nA VERIFICAR (protocolo correcto pero mapeo menos probado; probalos contra el equipo real):\n")
        for a in avisos_verificar:
            sys.stderr.write("  - %s\n" % a)
    if descartes:
        sys.stderr.write("\nDescartados en detalle:\n")
        for d in descartes:
            sys.stderr.write("  - %s\n" % d)
    return 0


if __name__ == "__main__":
    sys.exit(main())
)IRX42";

const char SCRIPT_BAT[] PROGMEM = R"IRX42(
@echo off
rem ============================================================
rem  convertir_ir.bat  -  Lanzador para Windows
rem  Arrastra uno o varios archivos .ir / .csv sobre este .bat,
rem  o ejecutalo desde la terminal:  convertir_ir.bat control.ir
rem  La salida se guarda como <archivo>_importar.txt al lado del
rem  primer archivo, lista para pegar en "Importar dispositivo".
rem ============================================================
setlocal
set "PY=py"
where py >nul 2>nul || set "PY=python"

if "%~1"=="" (
  echo.
  echo  Arrastra un archivo .ir o .csv sobre este .bat,
  echo  o usa la terminal:  convertir_ir.bat archivo.ir
  echo.
  pause
  exit /b 0
)

%PY% "%~dp0convertir_ir.py" %* -o "%~dpn1_importar.txt"
echo.
echo  Salida guardada en: %~dpn1_importar.txt
echo.
pause
)IRX42";

const char SCRIPT_SH[] PROGMEM = R"IRX42(
#!/usr/bin/env bash
# ============================================================
#  convertir_ir.sh  -  Lanzador para GNU/Linux
#  Uso:   ./convertir_ir.sh control.ir
#         ./convertir_ir.sh *.csv
#  La salida se guarda como <archivo>_importar.txt al lado del
#  primer archivo, lista para pegar en "Importar dispositivo".
# ============================================================
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v python3 >/dev/null 2>&1; then
  echo "Falta Python 3. Instalalo con: sudo apt install python3" >&2
  exit 1
fi

if [ "$#" -eq 0 ]; then
  echo "Uso: $(basename "$0") archivo.ir [mas archivos...]"
  echo "     $(basename "$0") *.csv"
  exit 0
fi

# Nombre de salida a partir del primer archivo
primero="$1"
base="${primero%.*}"
salida="${base}_importar.txt"

python3 "$DIR/convertir_ir.py" "$@" -o "$salida"
echo ""
echo "Salida guardada en: $salida"
)IRX42";


// --- IR TX ---
const uint16_t IR_TX_PIN = 25;
IRsend irsend(IR_TX_PIN);
IRac acCtrl(IR_TX_PIN);

// --- Sensores de incendio ---
const uint8_t MQ2_PIN     = 36;   // humo (analogico, via divisor)
const uint8_t LLAMA_PIN   = 35;   // llama (digital)
const uint8_t BUZZER_PIN  = 13;   // buzzer
const uint8_t DS18B20_PIN = 4;    // temperatura (1-Wire)
const uint8_t BOOT_PIN    = 0;    // reset fisico de alarma

// --- relavadores ---
const uint8_t RELE_PIN = 12;      // relé de accionadores (GPIO12)
const uint8_t RELE_ON  = LOW;     // activo en bajo (confirmado en Etapa 4)
const uint8_t RELE_OFF = HIGH;

OneWire oneWireDS(DS18B20_PIN);
DallasTemperature ds(&oneWireDS);

// Umbrales: ahora recalibrables y guardados en cfg (cfg.humoPre/humoAlarm/tempPre/tempAlarm)

// Estado de la alarma
enum EstadoAlarma { AL_NORMAL, AL_PRE, AL_ALARMA };
EstadoAlarma estadoAlarma = AL_NORMAL;
bool alarmaEnclavada = false;
uint32_t ultimoBip = 0; bool bipOn = false;
uint32_t bootTimeSensores = 0;
const uint32_t WARMUP_MS = 1200000;

// Ultimas lecturas (para la web)
uint16_t ultHumo = 0;
bool     ultLlama = false;
float    ultTemp = 0;
bool     tempErrorReg = false;

// --- Deteccion de salto repentino de humo (robusta ante la deriva del MQ-2) ---
// Guardamos una muestra por segundo en un ring (hasta HUMO_HIST_MAX seg) y
// medimos el "salto" como: valor actual - minimo de la ventana. Asi no importa
// el nivel nominal (que varia entre arranques), solo el aumento brusco.
// Costo: 240 bytes de RAM.
#define HUMO_HIST_MAX 120
uint16_t humoHist[HUMO_HIST_MAX];
uint8_t  humoHistN = 0;        // muestras validas acumuladas (<= HUMO_HIST_MAX)
uint8_t  humoHistPos = 0;      // proxima posicion a escribir
uint16_t humoSaltoActual = 0;  // ultimo salto calculado (para alarma y display)
// Referencia congelada para el auto-reset en modo salto: nivel de humo por
// encima del cual se considera que "sigue habiendo humo" (el delta decae si el
// humo se sostiene, pero este nivel absoluto no), capturado al disparar.
uint16_t humoRefNivel = 0;
bool     humoRefValido = false;
void muestrearHumo(uint16_t valor){
  humoHist[humoHistPos] = valor;
  humoHistPos = (humoHistPos + 1) % HUMO_HIST_MAX;
  if(humoHistN < HUMO_HIST_MAX) humoHistN++;
}
uint16_t saltoHumo(uint16_t actual, uint16_t seg){
  if(seg < 1) seg = 1;
  uint16_t n = (seg < humoHistN) ? seg : humoHistN;   // no mirar mas atras de lo que hay
  if(n == 0) return 0;
  uint16_t mn = actual;
  for(uint16_t k=1;k<=n;k++){
    int pos = (int)humoHistPos - (int)k;
    while(pos < 0) pos += HUMO_HIST_MAX;
    if(humoHist[pos] < mn) mn = humoHist[pos];
  }
  return (actual > mn) ? (uint16_t)(actual - mn) : 0;
}
uint32_t ultLecturaMs = 0;
bool     pruebaAlarma = false;   // disparo manual de prueba desde la web

// --- IR TX ---
decode_type_t acProtoDeTexto(const String& p){
  String u=p; u.toUpperCase();
  if(u=="ELECTRA")    return decode_type_t::ELECTRA_AC;
  if(u=="COOLIX")     return decode_type_t::COOLIX;
  if(u=="GREE")       return decode_type_t::GREE;
  if(u=="MIDEA")      return decode_type_t::MIDEA;
  if(u=="MIDEA24")    return decode_type_t::MIDEA24;
  if(u=="DAIKIN")     return decode_type_t::DAIKIN;
  if(u=="FUJITSU")    return decode_type_t::FUJITSU_AC;
  if(u=="MITSUBISHI") return decode_type_t::MITSUBISHI_AC;
  if(u=="LG")         return decode_type_t::LG;
  if(u=="SAMSUNG")    return decode_type_t::SAMSUNG_AC;
  if(u=="PANASONIC")  return decode_type_t::PANASONIC_AC;
  if(u=="HAIER")      return decode_type_t::HAIER_AC;
  if(u=="HITACHI")    return decode_type_t::HITACHI_AC;
  if(u=="TCL")        return decode_type_t::TCL112AC;
  if(u=="KELVINATOR") return decode_type_t::KELVINATOR;
  if(u=="WHIRLPOOL")  return decode_type_t::WHIRLPOOL_AC;
  if(u=="CARRIER")    return decode_type_t::CARRIER_AC;
  if(u=="TECO")       return decode_type_t::TECO;
  if(u=="GOODWEATHER")return decode_type_t::GOODWEATHER;
  return decode_type_t::UNKNOWN;
}
bool guardarEstadoAire(const String& id, const String& nombre, int columnas, const String& acp,
                       const String& pw,const String& tp,const String& md,const String& fn,
                       const String& sv,const String& sh,const String& tb,const String& qt,const String& cl){
  SdLock _sd;
  String full=String(DIR_BASE)+"/"+id+".txt";
  File f=SD.open(full,FILE_WRITE); if(!f) return false;
  f.println("#IR-DEVICE v1");
  f.println("nombre:"+nombre);
  f.println("tipo:AC");
  f.println("ac_proto:"+acp);
  f.println("columnas:"+String(columnas));
  f.println("estado_power:"+pw);
  f.println("estado_temp:"+tp);
  f.println("estado_modo:"+md);
  f.println("estado_fan:"+fn);
  f.println("estado_swingv:"+sv);
  f.println("estado_swingh:"+sh);
  f.println("estado_turbo:"+tb);
  f.println("estado_quiet:"+qt);
  f.println("estado_clean:"+cl);
  f.println("#IR-FIN");
  f.close(); return true;
}
String enviarAire(const String& id, const String& btn){
  SdLock _sd;
  String full=String(DIR_BASE)+"/"+id+".txt";
  File f=SD.open(full,FILE_READ); if(!f) return "{\"ok\":false,\"msg\":\"no se pudo leer\"}";
  String nombre=""; int columnas=3; String acp="ELECTRA";
  String pw="off",tp="24",md="frio",fn="auto",sv="off",sh="off",tb="off",qt="off",cl="off";
  while(f.available()){
    String l=f.readStringUntil('\n'); l.trim();
    if(l.startsWith("nombre:")) nombre=l.substring(7);
    else if(l.startsWith("ac_proto:")) acp=l.substring(9);
    else if(l.startsWith("columnas:")) columnas=l.substring(9).toInt();
    else if(l.startsWith("estado_power:")) pw=l.substring(13);
    else if(l.startsWith("estado_temp:")) tp=l.substring(12);
    else if(l.startsWith("estado_modo:")) md=l.substring(12);
    else if(l.startsWith("estado_fan:")) fn=l.substring(11);
    else if(l.startsWith("estado_swingv:")) sv=l.substring(14);
    else if(l.startsWith("estado_swingh:")) sh=l.substring(14);
    else if(l.startsWith("estado_turbo:")) tb=l.substring(13);
    else if(l.startsWith("estado_quiet:")) qt=l.substring(13);
    else if(l.startsWith("estado_clean:")) cl=l.substring(13);
  }
  f.close();
  if(btn=="Power"){ pw=(pw=="on")?"off":"on"; }
  else {
    pw="on";
    if(btn=="Temp +"){ int t=tp.toInt(); if(t<30) t++; tp=String(t); }
    else if(btn=="Temp -"){ int t=tp.toInt(); if(t>16) t--; tp=String(t); }
    else if(btn=="Modo"){ md=(md=="frio")?"calor":(md=="calor")?"seco":(md=="seco")?"vent":(md=="vent")?"auto":"frio"; }
    else if(btn=="Ventilador"){ fn=(fn=="auto")?"bajo":(fn=="bajo")?"medio":(fn=="medio")?"alto":"auto"; }
    else if(btn=="Swing V"){ sv=(sv=="on")?"off":"on"; }
    else if(btn=="Swing H"){ sh=(sh=="on")?"off":"on"; }
    else if(btn=="Turbo"){ tb=(tb=="on")?"off":"on"; }
    else if(btn=="Quiet"){ qt=(qt=="on")?"off":"on"; }
    else if(btn=="Clean"){ cl=(cl=="on")?"off":"on"; }
  }
  decode_type_t vendor=acProtoDeTexto(acp);
  if(vendor==decode_type_t::UNKNOWN) return "{\"ok\":false,\"msg\":\"protocolo de aire no soportado\"}";
  acCtrl.next.protocol=vendor; acCtrl.next.model=1;
  acCtrl.next.power=(pw=="on"); acCtrl.next.celsius=true; acCtrl.next.degrees=tp.toInt();
  acCtrl.next.mode=(md=="frio")?stdAc::opmode_t::kCool:(md=="calor")?stdAc::opmode_t::kHeat:
                   (md=="seco")?stdAc::opmode_t::kDry:(md=="vent")?stdAc::opmode_t::kFan:stdAc::opmode_t::kAuto;
  acCtrl.next.fanspeed=(fn=="bajo")?stdAc::fanspeed_t::kLow:(fn=="medio")?stdAc::fanspeed_t::kMedium:
                       (fn=="alto")?stdAc::fanspeed_t::kHigh:stdAc::fanspeed_t::kAuto;
  acCtrl.next.swingv=(sv=="on")?stdAc::swingv_t::kAuto:stdAc::swingv_t::kOff;
  acCtrl.next.swingh=(sh=="on")?stdAc::swingh_t::kAuto:stdAc::swingh_t::kOff;
  acCtrl.next.turbo=(tb=="on"); acCtrl.next.quiet=(qt=="on"); acCtrl.next.clean=(cl=="on");
  acCtrl.next.light=false; acCtrl.next.econo=false; acCtrl.next.filter=false;
  acCtrl.next.beep=false; acCtrl.next.sleep=-1;
  bool ok=acCtrl.sendAc();
  if(!ok) return "{\"ok\":false,\"msg\":\"no se pudo emitir para este aire\"}";
  guardarEstadoAire(id,nombre,columnas,acp,pw,tp,md,fn,sv,sh,tb,qt,cl);
  return "{\"ok\":true,\"estado\":{\"power\":\""+pw+"\",\"temp\":\""+tp+"\",\"modo\":\""+md+"\",\"fan\":\""+fn+"\"}}";
}
// Aplica a un aire un ESTADO MANUAL completo (perfil personalizado). 'estadoTxt' es el
// mismo texto que muestra la lista de dispositivos, con "Estado:" opcional, p.ej.:
//   "Estado: on | 20C | frio | fan auto"   ->   power | tempC | modo | fan X
// Valida el formato y, a diferencia de enviarAire, fija valores absolutos (no alterna).
String enviarAireManual(const String& id, const String& estadoTxt){
  String t = estadoTxt; t.trim();
  if(t.startsWith("Estado:")) { t = t.substring(7); t.trim(); }
  // Debe haber exactamente 3 separadores '|' (4 campos)
  int p1=t.indexOf('|'); int p2=(p1<0)?-1:t.indexOf('|',p1+1);
  int p3=(p2<0)?-1:t.indexOf('|',p2+1); int p4=(p3<0)?-1:t.indexOf('|',p3+1);
  if(p1<0||p2<0||p3<0||p4>=0) return "{\"ok\":false,\"msg\":\"formato invalido (use: power | NNC | modo | fan X)\"}";
  String pw=t.substring(0,p1); pw.trim(); pw.toLowerCase();
  String tpS=t.substring(p1+1,p2); tpS.trim();
  String md=t.substring(p2+1,p3); md.trim(); md.toLowerCase();
  String fnS=t.substring(p3+1); fnS.trim(); fnS.toLowerCase();
  if(pw!="on" && pw!="off") return "{\"ok\":false,\"msg\":\"power debe ser on u off\"}";
  tpS.replace("C",""); tpS.replace("c",""); tpS.trim();
  for(uint16_t i=0;i<tpS.length();i++){ if(!isDigit(tpS[i])) return "{\"ok\":false,\"msg\":\"temperatura invalida\"}"; }
  int tp=tpS.toInt();
  if(tp<16 || tp>30) return "{\"ok\":false,\"msg\":\"temperatura fuera de rango (16-30)\"}";
  if(md!="frio"&&md!="calor"&&md!="seco"&&md!="vent"&&md!="auto") return "{\"ok\":false,\"msg\":\"modo invalido (frio/calor/seco/vent/auto)\"}";
  if(fnS.startsWith("fan")){ fnS=fnS.substring(3); fnS.trim(); }
  if(fnS!="auto"&&fnS!="bajo"&&fnS!="medio"&&fnS!="alto") return "{\"ok\":false,\"msg\":\"ventilador invalido (auto/bajo/medio/alto)\"}";

  SdLock _sd;
  String full=String(DIR_BASE)+"/"+id+".txt";
  File f=SD.open(full,FILE_READ); if(!f) return "{\"ok\":false,\"msg\":\"no se pudo leer\"}";
  String nombre=""; int columnas=3; String acp="ELECTRA";
  while(f.available()){
    String l=f.readStringUntil('\n'); l.trim();
    if(l.startsWith("nombre:")) nombre=l.substring(7);
    else if(l.startsWith("ac_proto:")) acp=l.substring(9);
    else if(l.startsWith("columnas:")) columnas=l.substring(9).toInt();
  }
  f.close();
  decode_type_t vendor=acProtoDeTexto(acp);
  if(vendor==decode_type_t::UNKNOWN) return "{\"ok\":false,\"msg\":\"protocolo de aire no soportado\"}";
  acCtrl.next.protocol=vendor; acCtrl.next.model=1;
  acCtrl.next.power=(pw=="on"); acCtrl.next.celsius=true; acCtrl.next.degrees=tp;
  acCtrl.next.mode=(md=="frio")?stdAc::opmode_t::kCool:(md=="calor")?stdAc::opmode_t::kHeat:
                   (md=="seco")?stdAc::opmode_t::kDry:(md=="vent")?stdAc::opmode_t::kFan:stdAc::opmode_t::kAuto;
  acCtrl.next.fanspeed=(fnS=="bajo")?stdAc::fanspeed_t::kLow:(fnS=="medio")?stdAc::fanspeed_t::kMedium:
                       (fnS=="alto")?stdAc::fanspeed_t::kHigh:stdAc::fanspeed_t::kAuto;
  acCtrl.next.swingv=stdAc::swingv_t::kOff; acCtrl.next.swingh=stdAc::swingh_t::kOff;
  acCtrl.next.turbo=false; acCtrl.next.quiet=false; acCtrl.next.clean=false;
  acCtrl.next.light=false; acCtrl.next.econo=false; acCtrl.next.filter=false;
  acCtrl.next.beep=false; acCtrl.next.sleep=-1;
  bool ok=acCtrl.sendAc();
  if(!ok) return "{\"ok\":false,\"msg\":\"no se pudo emitir para este aire\"}";
  String tpStr=String(tp);
  guardarEstadoAire(id,nombre,columnas,acp,pw,tpStr,md,fnS,"off","off","off","off","off");
  return "{\"ok\":true,\"estado\":{\"power\":\""+pw+"\",\"temp\":\""+tpStr+"\",\"modo\":\""+md+"\",\"fan\":\""+fnS+"\"}}";
}
String enviarClonado(const String& id, const String& btn){
  SdLock _sd;
  String full=String(DIR_BASE)+"/"+id+".txt";
  File f=SD.open(full,FILE_READ); if(!f) return "{\"ok\":false,\"msg\":\"no se pudo leer\"}";
  String nomBtn="",crcLeido="",datos=""; bool encontrado=false; bool enBoton=false;
  while(f.available()){
    String l=f.readStringUntil('\n'); l.trim();
    if(l=="#BOTON"){ enBoton=true; nomBtn=""; crcLeido=""; datos=""; continue; }
    if(enBoton){
      if(l.startsWith("nombre:")) nomBtn=l.substring(7);
      else if(l.startsWith("crc:")) crcLeido=l.substring(4);
      else if(l.startsWith("datos:")){ datos=l.substring(6); if(nomBtn==btn){ encontrado=true; break; } }
    }
  }
  f.close();
  if(!encontrado) return "{\"ok\":false,\"msg\":\"boton no encontrado\"}";
  if(datos.length()==0) return "{\"ok\":false,\"msg\":\"sin datos\"}";
  uint16_t crcCalc=crc16(datos); uint16_t crcArch=(uint16_t)strtol(crcLeido.c_str(),NULL,16);
  if(crcCalc!=crcArch) return "{\"ok\":false,\"msg\":\"checksum invalido, senal descartada\"}";
  uint16_t n=1; for(uint16_t i=0;i<datos.length();i++) if(datos[i]==',') n++;
  uint16_t* buf=(uint16_t*)malloc(n*sizeof(uint16_t)); if(!buf) return "{\"ok\":false,\"msg\":\"sin memoria\"}";
  uint16_t idx=0,ini=0;
  for(uint16_t i=0;i<=datos.length();i++){
    if(i==datos.length()||datos[i]==','){
      long v=datos.substring(ini,i).toInt();
      if(v<=0||v>70000){ free(buf); return "{\"ok\":false,\"msg\":\"dato fuera de rango\"}"; }
      buf[idx++]=(uint16_t)v; ini=i+1;
    }
  }
  irsend.sendRaw(buf,n,38); free(buf);
  return "{\"ok\":true,\"msg\":\"enviado\"}";
}

// --- IR RX ---
const uint16_t IR_RX_PIN = 34;
const uint16_t CAPTURE_BUFFER_SIZE = 1024;
const uint8_t  IR_TIMEOUT = 50;
IRrecv irrecv(IR_RX_PIN, CAPTURE_BUFFER_SIZE, IR_TIMEOUT, true);
decode_results results;

enum ModoEscucha { ESC_IDENTIFICAR, ESC_RAW };
ModoEscucha modoEscucha = ESC_IDENTIFICAR;
String rawMejor=""; uint16_t rawMejorLen=0; String rawTempDatos="";
String rawATexto(volatile uint16_t* buf, uint16_t largo){
  String s=""; for(uint16_t i=1;i<largo;i++){ s+=String((uint16_t)buf[i],DEC); if(i<largo-1) s+=","; } return s;
}
enum EstadoIR { IR_INACTIVO, IR_ESCUCHANDO, IR_CAPTURADO, IR_TIMEOUT_IR };
volatile EstadoIR estadoIR = IR_INACTIVO;
const uint32_t ESCUCHA_MS = 10000;
uint32_t escuchaInicio = 0;
String capProtocolo=""; uint16_t capBits=0; uint64_t capValor=0; bool capReconocido=false;
decode_type_t capTipoProto=decode_type_t::UNKNOWN;

void iniciarEscuchaIR(ModoEscucha modo){
  modoEscucha=modo; estadoIR=IR_ESCUCHANDO; escuchaInicio=millis();
  capProtocolo=""; capBits=0; capValor=0; capReconocido=false; rawMejor=""; rawMejorLen=0;
  irrecv.enableIRIn(); irrecv.setTolerance(kTolerance+10);
}
void procesarEscuchaIR(){
  if(estadoIR != IR_ESCUCHANDO) return;
  uint32_t transcurrido=millis()-escuchaInicio;
  if(irrecv.decode(&results)){
    if(modoEscucha==ESC_IDENTIFICAR){
      if(results.decode_type!=UNKNOWN && results.bits>0){
        capProtocolo=typeToString(results.decode_type);
        capBits=results.bits; capValor=results.value; capReconocido=true;
        capTipoProto=results.decode_type; estadoIR=IR_CAPTURADO;
        mostrar("Senal captada!", capProtocolo.c_str(), "Protocolo conocido", NULL);
        return;
      } else irrecv.resume();
    } else {
      uint16_t largo=results.rawlen;
      if(largo>rawMejorLen && largo>10){ rawMejor=rawATexto(results.rawbuf,largo); rawMejorLen=largo; }
      irrecv.resume();
    }
  }
  if(transcurrido>=ESCUCHA_MS){
    if(modoEscucha==ESC_RAW){
      if(rawMejorLen>10){ rawTempDatos=rawMejor; estadoIR=IR_CAPTURADO; mostrar("Boton captado!","Listo para probar",NULL,NULL); }
      else { estadoIR=IR_TIMEOUT_IR; mostrar("Mapeo IR","Sin senal","Reintentar?",NULL); }
    } else { estadoIR=IR_TIMEOUT_IR; mostrar("Escucha IR","Tiempo agotado","Sin senal",NULL); }
    return;
  }
  uint8_t restante=(transcurrido<ESCUCHA_MS)?(ESCUCHA_MS-transcurrido)/1000+1:0;
  char l[24]; snprintf(l,sizeof(l),"Faltan: %d s",restante);
  if(modoEscucha==ESC_RAW) mostrar("Mapeando boton...","Apreta el boton",l,"varias veces");
  else mostrar("Escuchando IR...","Apunta el control",l,"al receptor");
}

String slugify(const String& nombre){
  String s="";
  for(uint16_t i=0;i<nombre.length();i++){ char c=nombre[i];
    if(c>='A'&&c<='Z') c=c-'A'+'a';
    if((c>='a'&&c<='z')||(c>='0'&&c<='9')) s+=c; else if(c==' '||c=='_'||c=='-') s+='_'; }
  while(s.startsWith("_")) s=s.substring(1);
  while(s.endsWith("_")) s=s.substring(0,s.length()-1);
  if(s.length()==0) s="dispositivo"; if(s.length()>30) s=s.substring(0,30);
  return s;
}
String idLibre(const String& base){
  SdLock _sd;
  if(!SD.exists((String(DIR_BASE)+"/"+base+".txt").c_str())) return base;
  for(int i=1;i<1000;i++){ String c=base+String(i); if(!SD.exists((String(DIR_BASE)+"/"+c+".txt").c_str())) return c; }
  return base+String(millis());
}
String idLibreRegla(const String& base){
  SdLock _sd;
  if(!SD.exists((String(REGLAS_DIR)+"/"+base+".txt").c_str())) return base;
  for(int i=1;i<1000;i++){ String c=base+String(i); if(!SD.exists((String(REGLAS_DIR)+"/"+c+".txt").c_str())) return c; }
  return base+String(millis());
}
String crearDispositivoConstruccion(const String& nombreVisible){
  SdLock _sd;
  String id=idLibre(slugify(nombreVisible));
  File f=SD.open((String(DIR_BASE)+"/"+id+".txt").c_str(),FILE_WRITE); if(!f) return "";
  f.println("#IR-DEVICE v1"); f.println("nombre:"+nombreVisible); f.println("tipo:RAW"); f.println("columnas:2");
  f.close(); return id;
}
bool appendBoton(const String& id, const String& nombreBtn, const String& datos){
  SdLock _sd;
  File f=SD.open((String(DIR_BASE)+"/"+id+".txt").c_str(),FILE_APPEND); if(!f) return false;
  f.println("#BOTON"); f.println("nombre:"+nombreBtn); f.println("crc:"+String(crc16(datos),HEX)); f.println("datos:"+datos);
  f.close(); return true;
}
bool finalizarDispositivo(const String& id){
  SdLock _sd;
  File f=SD.open((String(DIR_BASE)+"/"+id+".txt").c_str(),FILE_APPEND); if(!f) return false;
  f.println("#IR-FIN"); f.close(); return true;
}
bool enviarRawTexto(const String& datos){
  if(datos.length()==0) return false;
  uint16_t n=1; for(uint16_t i=0;i<datos.length();i++) if(datos[i]==',') n++;
  uint16_t* buf=(uint16_t*)malloc(n*sizeof(uint16_t)); if(!buf) return false;
  uint16_t idx=0,ini=0;
  for(uint16_t i=0;i<=datos.length();i++){
    if(i==datos.length()||datos[i]==','){ long v=datos.substring(ini,i).toInt();
      if(v<=0||v>70000){ free(buf); return false; } buf[idx++]=(uint16_t)v; ini=i+1; }
  }
  irsend.sendRaw(buf,n,38); free(buf); return true;
}
bool reescribirCampo(const String& id, const String& campo, const String& valorNuevo){
  SdLock _sd;
  String full=String(DIR_BASE)+"/"+id+".txt";
  File f=SD.open(full,FILE_READ); if(!f) return false;
  String contenido=""; bool cambiado=false;
  while(f.available()){ String l=f.readStringUntil('\n'); String lt=l; lt.trim();
    if(!cambiado && lt.startsWith(campo)){ contenido+=campo+valorNuevo+"\n"; cambiado=true; }
    else { contenido+=l; if(!l.endsWith("\n")) contenido+="\n"; } }
  f.close(); if(!cambiado) return false;
  File w=SD.open(full,FILE_WRITE); if(!w) return false; w.print(contenido); w.close(); return true;
}
bool renombrarBoton(const String& id, const String& viejo, const String& nuevo){
  SdLock _sd;
  String full=String(DIR_BASE)+"/"+id+".txt";
  File f=SD.open(full,FILE_READ); if(!f) return false;
  String contenido=""; bool enBoton=false; bool cambiado=false;
  while(f.available()){ String l=f.readStringUntil('\n'); String lt=l; lt.trim();
    if(lt=="#BOTON"){ enBoton=true; contenido+=l; if(!l.endsWith("\n")) contenido+="\n"; continue; }
    if(enBoton && lt.startsWith("nombre:")){ enBoton=false;
      if(!cambiado && lt.substring(7)==viejo){ contenido+="nombre:"+nuevo+"\n"; cambiado=true; }
      else { contenido+=l; if(!l.endsWith("\n")) contenido+="\n"; } continue; }
    contenido+=l; if(!l.endsWith("\n")) contenido+="\n"; }
  f.close(); if(!cambiado) return false;
  File w=SD.open(full,FILE_WRITE); if(!w) return false; w.print(contenido); w.close(); return true;
}
decode_type_t protoDeTexto(const String& p){
  String u=p; u.toUpperCase();
  if(u=="NEC") return decode_type_t::NEC;
  if(u=="SONY") return decode_type_t::SONY;
  if(u=="RC5") return decode_type_t::RC5;
  if(u=="RC6") return decode_type_t::RC6;
  if(u=="SAMSUNG") return decode_type_t::SAMSUNG;
  if(u=="PANASONIC") return decode_type_t::PANASONIC;
  if(u=="JVC") return decode_type_t::JVC;
  if(u=="SHARP") return decode_type_t::SHARP;
  if(u=="LG") return decode_type_t::LG;
  if(u=="DENON") return decode_type_t::DENON;
  if(u=="PIONEER") return decode_type_t::PIONEER;
  return decode_type_t::UNKNOWN;
}
String importarDispositivo(const String& texto){
  SdLock _sd;
  String nombre=""; int columnas=2; String botonesTxt="";
  int validos=0, descartados=0; String descartadosNombres="";
  int ini=0;
  while(ini<(int)texto.length()){
    int fin=texto.indexOf('\n',ini); if(fin<0) fin=texto.length();
    String linea=texto.substring(ini,fin); linea.trim(); ini=fin+1;
    if(linea.length()==0) continue;
    if(linea.startsWith("nombre:")){ nombre=linea.substring(7); nombre.trim(); }
    else if(linea.startsWith("columnas:")){ int c=linea.substring(9).toInt(); if(c>=2&&c<=4) columnas=c; }
    else if(linea.startsWith("boton:")){
      String resto=linea.substring(6);
      int p1=resto.indexOf('|'), p2=resto.indexOf('|',p1+1), p3=resto.indexOf('|',p2+1);
      if(p1<0||p2<0||p3<0){ descartados++; continue; }
      String bnom=resto.substring(0,p1); bnom.trim();
      String bpro=resto.substring(p1+1,p2); bpro.trim();
      String bhex=resto.substring(p2+1,p3); bhex.trim();
      String bbit=resto.substring(p3+1); bbit.trim();
      decode_type_t tp=protoDeTexto(bpro); int bits=bbit.toInt();
      bool hexOk=bhex.length()>0 && bhex.length()<=16;
      for(uint16_t i=0;i<bhex.length();i++){ char c=bhex[i]; if(!isxdigit(c)){ hexOk=false; break; } }
      if(bnom.length()==0 || tp==decode_type_t::UNKNOWN || bits<=0 || bits>64 || !hexOk){
        descartados++; if(descartadosNombres.length()) descartadosNombres+=", ";
        descartadosNombres+=(bnom.length()?bnom:String("(sin nombre)")); continue;
      }
      String payload=bpro+","+bhex+","+bbit;
      botonesTxt+="#BOTON\nnombre:"+bnom+"\nproto:"+bpro+"\nhex:"+bhex+"\nbits:"+bbit+"\ncrc:"+String(crc16(payload),HEX)+"\n";
      validos++;
    }
  }
  if(nombre.length()==0) return "{\"ok\":false,\"msg\":\"falta el nombre del dispositivo\"}";
  if(validos==0) return "{\"ok\":false,\"msg\":\"ningun boton valido\"}";
  String id=idLibre(slugify(nombre));
  File f=SD.open((String(DIR_BASE)+"/"+id+".txt").c_str(),FILE_WRITE);
  if(!f) return "{\"ok\":false,\"msg\":\"no se pudo crear el archivo\"}";
  f.println("#IR-DEVICE v1"); f.println("nombre:"+nombre); f.println("tipo:PROTO_HEX"); f.println("columnas:"+String(columnas));
  f.print(botonesTxt); f.println("#IR-FIN"); f.close();
  String j="{\"ok\":true,\"validos\":"+String(validos)+",\"descartados\":"+String(descartados);
  if(descartados>0) j+=",\"descartadosNombres\":\""+jsonEscape(descartadosNombres)+"\"";
  j+="}"; return j;
}
String enviarProtoHex(const String& id, const String& btn){
  SdLock _sd;
  String full=String(DIR_BASE)+"/"+id+".txt";
  File f=SD.open(full,FILE_READ); if(!f) return "{\"ok\":false,\"msg\":\"no se pudo leer\"}";
  String nomBtn="",proto="",hex="",bits="",crcLeido=""; bool encontrado=false; bool enBoton=false;
  while(f.available()){
    String l=f.readStringUntil('\n'); l.trim();
    if(l=="#BOTON"){ enBoton=true; nomBtn=proto=hex=bits=crcLeido=""; continue; }
    if(enBoton){
      if(l.startsWith("nombre:")) nomBtn=l.substring(7);
      else if(l.startsWith("proto:")) proto=l.substring(6);
      else if(l.startsWith("hex:")) hex=l.substring(4);
      else if(l.startsWith("bits:")) bits=l.substring(5);
      else if(l.startsWith("crc:")){ crcLeido=l.substring(4); if(nomBtn==btn){ encontrado=true; break; } }
    }
  }
  f.close();
  if(!encontrado) return "{\"ok\":false,\"msg\":\"boton no encontrado\"}";
  String payload=proto+","+hex+","+bits;
  uint16_t crcCalc=crc16(payload); uint16_t crcArch=(uint16_t)strtol(crcLeido.c_str(),NULL,16);
  if(crcCalc!=crcArch) return "{\"ok\":false,\"msg\":\"checksum invalido, senal descartada\"}";
  decode_type_t tp=protoDeTexto(proto);
  if(tp==decode_type_t::UNKNOWN) return "{\"ok\":false,\"msg\":\"protocolo no emitible\"}";
  uint64_t data=(uint64_t)strtoull(hex.c_str(),NULL,16);
  uint16_t nbits=bits.toInt(); uint16_t rep=(tp==decode_type_t::SONY)?2:0;
  bool ok=irsend.send(tp,data,nbits,rep);
  return ok?"{\"ok\":true,\"msg\":\"enviado\"}":"{\"ok\":false,\"msg\":\"error al emitir\"}";
}

uint16_t leerHumo(){
  uint32_t s=0; for(uint8_t i=0;i<8;i++){ s+=analogRead(MQ2_PIN); } return s/8;
}

// Envia una emergencia por LoRa como BROADCAST (destino '*'): todos los nodos
// la aceptan. Antes se enviaba un frame dirigido a cada peer, lo que hacia que
// cada receptora rechazara los dirigidos a las OTRAS con "no es para mi".
void enviarEmergenciaLoRa(){
  if(!loraOk) return;
  String cuerpo = cfg.miId+"#*#"+cfg.loraToken+"#EMERGENCIA#incendio";
  uint16_t crc = crc16(cuerpo);
  LoRa.beginPacket(); LoRa.print(cuerpo+"#"+String(crc,HEX)); LoRa.endPacket();
  LoRa.receive();
  DBGLN("Emergencia enviada (broadcast *)");
}

// Avisa a los otros nodos que la alarma de incendio ceso (broadcast, una vez al
// salir del estado de alarma). Si se pierde, la alerta remota igual se auto-apaga
// por timeout en las receptoras.
void enviarFinEmergenciaLoRa(){
  if(!loraOk) return;
  String cuerpo = cfg.miId+"#*#"+cfg.loraToken+"#EMERGENCIA_FIN#fin";
  uint16_t crc = crc16(cuerpo);
  LoRa.beginPacket(); LoRa.print(cuerpo+"#"+String(crc,HEX)); LoRa.endPacket();
  LoRa.receive();
  DBGLN("Fin de emergencia enviado (broadcast *)");
}

// Muestra el aviso de incendio con inversion de video alternada
void mostrarAvisoIncendio(){
  u8g2.clearBuffer();
  if(pantallaInvertida){
    // Fondo encendido, letras apagadas
    u8g2.drawBox(0,0,128,64);
    u8g2.setDrawColor(0);
  } else {
    // Fondo apagado, letras encendidas
    u8g2.setDrawColor(1);
  }
  // IP (del WiFi o del AP) centrada en la parte superior
  u8g2.setFont(u8g2_font_5x7_tr);
  { String ip = ipTexto.length() ? ipTexto : String("sin red");
    int w = u8g2.getStrWidth(ip.c_str());
    u8g2.drawStr((128-w)/2, 9, ip.c_str()); }
  u8g2.setFont(u8g2_font_ncenB14_tr);
  u8g2.drawStr(14,34,"INCENDIO");
  u8g2.setFont(u8g2_font_6x12_tr);
  bool silenciado = (millis() < snoozeHastaMs);
  u8g2.drawStr(10,54, silenciado ? "(silenciado)" : "** ALARMA **");
  u8g2.setDrawColor(1);   // restaurar
  u8g2.sendBuffer();
}

// Forward declarations
void dispararReglaLoRa(const String& nombreComando);
void dispararReglaAlarma(const String& evento);
void registrarEventoAlarma(const String& razon);   // historial de alarmas (definido tras timestampLog)
bool condicionesCumplen(const Regla& r);
void ejecutarAccion(const Regla& r);
bool enviarNtfy(const String& mensaje);
void enviarNotificacion(const String& mensaje);
void responderEstado(const String& destino);
void registrarNivel(uint8_t nivel, const String& evento);
void registrar(const String& evento);

// Tras silenciar/resetear una alarma disparada por humo, arranca la pausa del sensor
// de humo (ver globales). Se invoca desde cada via de silencio (boton web, BOOT, regla).
void pausarHumoTrasSilencio(){
  if(alarmaFueHumo){
    humoPausaHastaMs = millis() + PAUSA_HUMO_MS;
    registrar("ALARMA: pausa de humo "+String(PAUSA_HUMO_MS/60000)+" min tras silenciar");
  }
  alarmaFueHumo = false;
}

void procesarAlarma(){
  // Si la alarma esta DESACTIVADA (interruptor 2a), no leemos ni evaluamos
  if(!cfg.alarmaActiva){
    if(estadoAlarma!=AL_NORMAL || alarmaEnclavada || pruebaAlarma){
      estadoAlarma=AL_NORMAL; alarmaEnclavada=false; pruebaAlarma=false; alarmaFueHumo=false; humoPausaHastaMs=0;
      registrar("ALARMA: desactivada");
    }
    // Mute duro: mientras la alarma este apagada, el buzzer se fuerza a LOW en
    // cada ciclo (no solo en la transicion) y se cancela cualquier bip pendiente
    // del aviso de sensor. Asi nada puede dejar el buzzer sonando con la alarma off.
    digitalWrite(BUZZER_PIN,LOW);
    pitidoDescHasta=0;
    return;
  }

  // Reset por boton fisico BOOT
  if(digitalRead(BOOT_PIN)==LOW && alarmaEnclavada){
    alarmaEnclavada=false; estadoAlarma=AL_NORMAL; pruebaAlarma=false; registrar("ALARMA: reseteada");
    alarmaSilenciadaBoot=true;   // este toque silencio una alarma: el handler de BOOT no debe disparar ademas la regla BOOT
    dispararReglaAlarma("fin");
    digitalWrite(BUZZER_PIN,LOW);
    snoozeHastaMs=0; ultimaEmergenciaMs=0;
    pausarHumoTrasSilencio();   // si fue por humo, inicia la pausa del sensor
    DBGLN("Alarma reseteada (BOOT)");
    delay(300);
  }

  // Leemos y evaluamos sensores SOLO si la deteccion local esta activa
  if(cfg.deteccionLocal){
    // El sensor de humo esta activo solo si al menos un modo (fijo o salto) lo esta.
    bool humoActivo = cfg.humoFijoActivo || cfg.humoSaltoActivo;
    bool calentando = (millis()-bootTimeSensores) < WARMUP_MS;
    // Leemos sensores cada ~1s
    if(millis()-ultLecturaMs > 1000){
      ultLecturaMs=millis();
      ultHumo  = humoActivo ? leerHumo() : 0;
      ultLlama = (digitalRead(LLAMA_PIN)==LOW);   // (tu logica actual)
      // Muestreo para el modo salto (solo ya estabilizado, para no falsear con el warmup)
      if(cfg.humoSaltoActivo && !calentando){
        muestrearHumo(ultHumo);
        humoSaltoActual = saltoHumo(ultHumo, cfg.humoSaltoSeg);
      } else {
        // Cuando no se muestrea (modo salto OFF o en warmup), limpiamos la
        // ventana: asi al reactivar se reconstruye desde cero y no dispara por
        // comparar contra muestras viejas (baseline distinto).
        humoSaltoActual = 0; humoHistN = 0; humoHistPos = 0;
      }
    }
    // Evaluacion - solo si no esta enclavada
    if(!alarmaEnclavada){
      humoRefValido = false;   // la referencia de salto solo vale mientras esta enclavada
      bool humoAlarm=false, humoPre=false, saltoAlarmNow=false;
      // Durante la pausa de humo (tras silenciar) no evaluamos el humo: asi el humo
      // residual no re-dispara. Llama y temperatura (abajo) siguen evaluandose.
      // Resta con signo: robusta al wrap de millis(); humoPausaHastaMs==0 = sin pausa.
      bool enPausaHumo = humoPausaHastaMs && ((int32_t)(millis()-humoPausaHastaMs) < 0);
      if(humoActivo && !calentando && !enPausaHumo){
        if(cfg.humoFijoActivo){ if(ultHumo>=cfg.humoAlarm) humoAlarm=true; if(ultHumo>=cfg.humoPre) humoPre=true; }
        if(cfg.humoSaltoActivo){ if(humoSaltoActual>=cfg.humoSaltoAlarm){ humoAlarm=true; saltoAlarmNow=true; } if(humoSaltoActual>=cfg.humoSaltoPre) humoPre=true; }
      }
      bool tempAlarm = (ultTemp>=cfg.tempAlarm);
      bool tempPre   = (ultTemp>=cfg.tempPre);
      if(pruebaAlarma || ultLlama || humoAlarm || tempAlarm){
        // Si disparo por salto, congelamos un nivel de referencia (base + salto pre)
        // para que el auto-reset de 30 min no se apague mientras el humo siga alto.
        if(saltoAlarmNow){ uint16_t base=(ultHumo>humoSaltoActual)?(ultHumo-humoSaltoActual):0; humoRefNivel=base+cfg.humoSaltoPre; humoRefValido=true; }
        if(estadoAlarma!=AL_ALARMA) snoozeHastaMs=0;   // el if cubre SOLO esta linea
        dispararReglaAlarma("inicio");
        alarmaInicioMs=millis();
        estadoAlarma=AL_ALARMA; alarmaEnclavada=true;
        alarmaFueHumo = humoAlarm;   // ¿esta alarma incluye al sensor de humo? (para la pausa al silenciar)
        registrar("ALARMA: incendio detectado (local)");
        // Historial: armar la razon segun que disparo
        { String razon="";
          if(pruebaAlarma) razon="Prueba manual";
          else {
            if(ultLlama) razon+=(razon.length()?", ":"")+String("Sensor de llama");
            if(humoAlarm) razon+=(razon.length()?", ":"")+String("Humo");
            if(tempAlarm) razon+=(razon.length()?", ":"")+String("Temperatura alta");
          }
          if(razon.length()==0) razon="Incendio local";
          registrarEventoAlarma(razon);
        }
      } else if(humoPre || tempPre){
        estadoAlarma=AL_PRE;
      } else {
        estadoAlarma=AL_NORMAL;
      }
    }
  } else {
    // Deteccion local OFF: no leemos sensores. Mostramos valores "neutros".
    ultHumo=0; ultLlama=false; humoSaltoActual=0;
    // El estado de alarma solo cambia por prueba manual, no por sensores
    if(!alarmaEnclavada && pruebaAlarma){
      estadoAlarma=AL_ALARMA; alarmaEnclavada=true; snoozeHastaMs=0;   // la prueba siempre debe sonar
    }
  }

  // --- Timeout de 30 min: auto-reset SOLO si ya no hay indicios ---
  if(estadoAlarma==AL_ALARMA && alarmaInicioMs>0 && (millis()-alarmaInicioMs > ALARMA_TIMEOUT)){
    // ¿Siguen las condiciones normales? (sin humo alto, sin llama, sin temp alta)
    bool humoIndicio = (cfg.humoFijoActivo && ultHumo>=cfg.humoAlarm) ||
                       (cfg.humoSaltoActivo && humoRefValido && ultHumo>=humoRefNivel);
    bool sinIndicios = !humoIndicio && !ultLlama && (ultTemp < cfg.tempAlarm);
    if(sinIndicios){
      alarmaEnclavada=false; estadoAlarma=AL_NORMAL; pruebaAlarma=false;
      digitalWrite(BUZZER_PIN,LOW);
      snoozeHastaMs=0; ultimaEmergenciaMs=0; alarmaInicioMs=0; alarmaFueHumo=false;
      dispararReglaAlarma("fin");
      registrar("ALARMA: auto-reseteada por timeout 30min (sin indicios)");
    }
    // Si HAY indicios, no hace nada: la alarma sigue sonando
  }

  // --- Buzzer, emergencia y aviso visual, respetando snooze ---
  bool silenciado = (millis() < snoozeHastaMs);

  if(estadoAlarma==AL_ALARMA){
    // Buzzer: suena salvo que este en snooze
    if(!silenciado){
      if(millis()-ultimoBip>300){ bipOn=!bipOn; digitalWrite(BUZZER_PIN,bipOn?HIGH:LOW); ultimoBip=millis(); }
    } else {
      digitalWrite(BUZZER_PIN,LOW);   // silenciado: sin sonido
    }
    // Emergencia por LoRa cada 5s (siempre, aunque este silenciado el sonido local)
    if(millis()-ultimaEmergenciaMs > EMERGENCIA_INTERVALO){
      enviarEmergenciaLoRa();
      ultimaEmergenciaMs = millis();
    }
    // Aviso visual invertido cada 3s (siempre)
    if(millis()-ultimoParpadeoMs > 3000){
      pantallaInvertida = !pantallaInvertida;
      ultimoParpadeoMs = millis();
      mostrarAvisoIncendio();
    }
  } else if(estadoAlarma==AL_PRE){
    if(millis()-ultimoBip>1000){ bipOn=!bipOn; digitalWrite(BUZZER_PIN,bipOn?HIGH:LOW); ultimoBip=millis(); }
  } else {
    digitalWrite(BUZZER_PIN,LOW);
  }
}

// ==================== LoRa L3 (receptor de comandos) ====================
// Separa 's' por 'delim' en hasta maxCampos campos. Devuelve cuantos encontro.
int loraSeparar(const String& s, char delim, String campos[], int maxCampos){
  int n=0, ini=0;
  for(int i=0;i<=(int)s.length() && n<maxCampos;i++){
    if(i==(int)s.length() || s[i]==delim){ campos[n++]=s.substring(ini,i); ini=i+1; }
  }
  return n;
}
String ejecutarComandoIR(const String& arg){
  int sep = arg.indexOf('~');
  if(sep<0) return "arg IR invalido";
  String id  = arg.substring(0,sep);
  String btn = arg.substring(sep+1);
  if(!idValido(id)) return "id invalido";
  String nom,tipo;
  if(!infoDispositivo(String(DIR_BASE)+"/"+id+".txt",nom,tipo)) return "dispositivo no encontrado";
  String resp;
  if(tipo=="AC"){
    if(btn.startsWith("@EST@")) resp=enviarAireManual(id, btn.substring(5));   // estado manual (perfil)
    else resp=enviarAire(id,btn);
  }
  else if(tipo=="PROTO_HEX") resp=enviarProtoHex(id,btn);
  else resp=enviarClonado(id,btn);
  return (resp.indexOf("\"ok\":true")>=0) ? "IR enviado" : "IR fallo";
}

// Responde al comando ESTADO: arma el estado actual y lo transmite
void responderEstado(const String& destino){
  if(!loraOk) return;

  // Armamos el estado (simple por ahora)
  String estado = "";
  estado += "alarma:";
  estado += cfg.alarmaActiva ? "activa" : "inactiva";
  estado += ",incendio:";
  estado += (estadoAlarma==AL_ALARMA) ? "SI" : "no";
  estado += ",wifi:";
  estado += (modoRed==MODO_STA) ? "conectado" : "modoAP";

  String cuerpo = cfg.miId+"#"+destino+"#"+cfg.loraToken+"#ESTADO_RESP#"+estado;
  uint16_t crc = crc16(cuerpo);
  String msg = cuerpo + "#" + String(crc,HEX);

  delay(50);              // pequeña pausa: le damos tiempo al que pregunto a ponerse a escuchar
  LoRa.beginPacket();
  LoRa.print(msg);
  LoRa.endPacket();
  LoRa.receive();        // volvemos a escuchar

  DBGLN("Estado respondido a " + destino + ": " + estado);
}

DateTime obtenerHora();   // fwd (definida mas abajo)
String horaCorta(){
  DateTime n=obtenerHora();
  char b[6]; snprintf(b,sizeof(b),"%02d:%02d",n.hour(),n.minute());
  return String(b);
}

// Evento generico (estados, emergencias). Devuelve el indice donde se guardo.
int agregarEvento(const String& tipo, const String& texto){
  int idx=bufEventoIdx;
  bufferEventos[idx].tipo = tipo;
  bufferEventos[idx].texto = texto;
  bufferEventos[idx].encab = "";
  bufferEventos[idx].hora = horaCorta();
  bufferEventos[idx].rssi = 0; bufferEventos[idx].snr = 0;
  bufferEventos[idx].tieneSig = false; bufferEventos[idx].estadoMsg = 0;
  bufEventoIdx = (bufEventoIdx+1) % 15;
  if(bufEventoCant < 15) bufEventoCant++;
  if(tipo=="msg"){ msgNuevos++; comunicacionVista=false; }  // mensaje nuevo -> notificar
  return idx;
}

// Evento de chat con estructura (encabezado de direccion, cuerpo, señal). Devuelve indice.
int agregarEventoMsg(const String& tipo, const String& encab, const String& cuerpo,
                     bool tieneSig, int rssi, float snr){
  int idx=bufEventoIdx;
  bufferEventos[idx].tipo = tipo;
  bufferEventos[idx].texto = cuerpo;
  bufferEventos[idx].encab = encab;
  bufferEventos[idx].hora = horaCorta();
  bufferEventos[idx].rssi = rssi; bufferEventos[idx].snr = snr;
  bufferEventos[idx].tieneSig = tieneSig; bufferEventos[idx].estadoMsg = 0;
  bufEventoIdx = (bufEventoIdx+1) % 15;
  if(bufEventoCant < 15) bufEventoCant++;
  if(tipo=="msg"){ msgNuevos++; comunicacionVista=false; }
  return idx;
}

// Enviar un mensaje/comando libre por LoRa a el otro nodo
bool enviarLoRaComando(const String& destino, const String& comando, const String& arg){
  if(!loraOk) return false;
  String cuerpo = cfg.miId+"#"+destino+"#"+cfg.loraToken+"#"+comando+"#"+arg;
  uint16_t crc = crc16(cuerpo);
  String msg = cuerpo + "#" + String(crc,HEX);
  LoRa.beginPacket(); LoRa.print(msg); LoRa.endPacket();
  LoRa.receive();
  DBGLN("Enviado a "+destino+": " + comando + " / " + arg);
  return true;
}

// Envia un ACK de confirmacion al emisor (al recibir un comando)
void enviarAckLoRa(const String& destino){
  delay(30);   // breve pausa para que el emisor vuelva a escuchar
  String cuerpo = cfg.miId+"#"+destino+"#"+cfg.loraToken+"#ACK#ok";
  uint16_t crc = crc16(cuerpo);
  LoRa.beginPacket(); LoRa.print(cuerpo+"#"+String(crc,HEX)); LoRa.endPacket();
  LoRa.receive();
}

// ======================= Relay / retransmision por nodos =======================
String nuevoMsgId(){ return cfg.miId+"-"+String(++msgSeq); }
bool yaVisto(const String& id){ for(int i=0;i<SEEN_MAX;i++) if(seenIds[i]==id) return true; return false; }
void marcarVisto(const String& id){ seenIds[seenIdx]=id; seenIdx=(seenIdx+1)%SEEN_MAX; }
bool peerConocido(const String& id){ for(int i=0;i<cfg.cantPeers;i++) if(cfg.peers[i]==id) return true; return false; }

// Arma un frame de 6 campos (mismo formato que el resto) con su CRC
String armarFrameRelay(const String& origen, const String& destino, const String& cmd, const String& arg){
  String cuerpo = origen+"#"+destino+"#"+cfg.loraToken+"#"+cmd+"#"+arg;
  uint16_t crc = crc16(cuerpo);
  return cuerpo+"#"+String(crc,HEX);
}

// Ejecuta localmente un comando que llego por relay (CMD -> reglas; alarma remota)
void ejecutarRelayLocal(const String& origen, const String& cmdReal, const String& argReal){
  if(cmdReal=="CMD"){
    dispararReglaLoRa(argReal);
    registrar("LoRa: CMD '"+argReal+"' recibido via relay (origen "+origen+")");
  } else if(cmdReal=="ALARMA_ON"){
    cfg.alarmaActiva=true; guardarConfig();
    registrar("LoRa: ALARMA_ON recibido via relay (origen "+origen+")");
  } else if(cmdReal=="ALARMA_OFF"){
    cfg.alarmaActiva=false; guardarConfig();
    registrar("LoRa: ALARMA_OFF recibido via relay (origen "+origen+")");
  } else {
    registrarNivel(1, "Relay: comando '"+cmdReal+"' aun no soportado por relay");
  }
}

// Fase 2: envia el ACK punta a punta de regreso al origen (broadcast, se retransmite por nodos)
void enviarRelayAck(const String& origen, const String& origMsgId){
  if(!loraOk) return;
  delay(30);
  String ackId   = nuevoMsgId();
  marcarVisto(ackId);
  String payload = origen+"|"+origMsgId+"|"+ackId+"|"+String(cfg.relayTtl);   // ttl configurable
  String frame   = armarFrameRelay(cfg.miId, "*", "RLYACK", payload);
  LoRa.beginPacket(); LoRa.print(frame); LoRa.endPacket(); LoRa.receive();
  registrar("LoRa: ACK punta a punta enviado a "+origen);
}

// El origen confirma que su envio por relay llego al destino final
void confirmarRelay(const String& origMsgId, const String& de){
  if(relayPendActivo && relayPendMsgId==origMsgId){
    relayPendActivo=false;
    registrar("LoRa: "+relayPendDesc+" entregado via relay (ACK de "+de+")");
  }
}

// Emite un pedido de relay en broadcast (destino='*'): lo repite quien conozca al destino final
void broadcastRelay(const String& destinoFinal, const String& comando, const String& arg){
  if(!loraOk) return;
  String msgId   = nuevoMsgId();
  String payload = destinoFinal+"|"+comando+"|"+arg+"|"+msgId+"|"+String(cfg.relayTtl);   // ttl configurable (saltos)
  String frame   = armarFrameRelay(cfg.miId, "*", "RLY", payload);
  LoRa.beginPacket(); LoRa.print(frame); LoRa.endPacket(); LoRa.receive();
  marcarVisto(msgId);   // yo soy el origen: ya lo "vi" (evita re-procesar un rebote)
  // Queda pendiente de confirmacion punta a punta (Fase 2)
  relayPendActivo = true;
  relayPendMsgId  = msgId;
  relayPendDesc   = comando + (arg.length()? ("/"+arg) : "");
  relayPendMs     = millis();
  registrar("LoRa: "+relayPendDesc+" escalado a relay (destino "+destinoFinal+")");
}

// Encola un frame de malla para reenviarlo con jitter, sin bloquear el loop.
void encolarFwd(const String& frame){
  uint32_t cuando = millis() + random(RELAY_JITTER_MIN, RELAY_JITTER_MAX);
  for(int i=0;i<FWD_MAX;i++) if(!fwdCola[i].activo){ fwdCola[i].activo=true; fwdCola[i].frame=frame; fwdCola[i].cuando=cuando; return; }
  // cola llena: se descarta (el dedup/timeout tolera la perdida)
}
// Transmite los reenvios de malla cuyo jitter ya vencio (llamar desde el loop).
void gestionarFwdCola(){
  for(int i=0;i<FWD_MAX;i++){
    if(fwdCola[i].activo && (int32_t)(millis()-fwdCola[i].cuando) >= 0){
      LoRa.beginPacket(); LoRa.print(fwdCola[i].frame); LoRa.endPacket(); LoRa.receive();
      fwdCola[i].activo=false; fwdCola[i].frame="";
    }
  }
}

// Recibe un RLY (broadcast). payload = destinoFinal|cmd|arg|msgId|ttl
// Malla por inundacion (flooding): si el mensaje no es para mi, lo reenvio en
// broadcast mientras queden saltos (ttl), conservando el ORIGEN original. El
// anti-duplicado (msgId) corta bucles y reenvios repetidos; el jitter evita que
// varios nodos que reenvian el mismo frame se pisen en el aire.
void manejarRelayBroadcast(const String& origen, const String& payload){
  String p[5]; int np=loraSeparar(payload,'|',p,5);
  if(np<5){ registrarNivel(1,"RELAY: formato invalido"); return; }
  String destinoFinal=p[0], cmdReal=p[1], argReal=p[2], msgId=p[3]; int ttl=p[4].toInt();
  if(yaVisto(msgId)) return;        // ya procesado/reenviado: cortar (anti-bucle y anti-dup)
  marcarVisto(msgId);
  if(destinoFinal==cfg.miId){       // el mensaje es para mi -> ejecutar
    if(!peerConocido(origen)){ registrarNivel(1,"Relay rechazado: origen "+origen+" desconocido"); return; }
    ejecutarRelayLocal(origen, cmdReal, argReal);
    enviarRelayAck(origen, msgId);  // ACK punta a punta de vuelta (tambien se inunda)
  } else if(ttl>0){                 // no es para mi: reenvio (flooding) si quedan saltos
    String fwd   = destinoFinal+"|"+cmdReal+"|"+argReal+"|"+msgId+"|"+String(ttl-1);
    String frame = armarFrameRelay(origen, "*", "RLY", fwd);      // conserva el origen original
    encolarFwd(frame);              // jitter anti-colision NO bloqueante (lo envia el loop)
    registrar("RELAY: RLY para "+destinoFinal+" reenviado (saltos restantes "+String(ttl-1)+")");
  }
  // ttl agotado y no era para mi: se descarta en silencio (alcanzo su limite de saltos)
}

// Recibe un RLYD (entrega dirigida desde un relay). payload = cmd|arg|msgId|ttl
void manejarRelayEntrega(const String& origen, const String& payload){
  String p[4]; int np=loraSeparar(payload,'|',p,4);
  if(np<4){ registrarNivel(1,"RLYD: formato invalido"); return; }
  String cmdReal=p[0], argReal=p[1], msgId=p[2];
  if(yaVisto(msgId)) return;
  marcarVisto(msgId);
  if(!peerConocido(origen)){ registrarNivel(1,"Mensaje relay rechazado: origen "+origen+" desconocido"); return; }
  ejecutarRelayLocal(origen, cmdReal, argReal);
  enviarRelayAck(origen, msgId);                     // ACK punta a punta de vuelta
}

// Recibe un RLYACK (broadcast). payload = destinoO|origMsgId|ackId|ttl
void manejarRelayAckBroadcast(const String& de, const String& payload){
  String p[4]; int np=loraSeparar(payload,'|',p,4);
  if(np<4){ registrarNivel(1,"RLYACK: formato invalido"); return; }
  String destinoO=p[0], origMsgId=p[1], ackId=p[2]; int ttl=p[3].toInt();
  if(yaVisto(ackId)) return;
  marcarVisto(ackId);
  if(destinoO==cfg.miId){                       // el ACK es para mi (soy el origen)
    confirmarRelay(origMsgId, de);
  } else if(ttl>0){                             // no es para mi: reenvio el ACK (flooding)
    String fwd   = destinoO+"|"+origMsgId+"|"+ackId+"|"+String(ttl-1);
    String frame = armarFrameRelay(cfg.miId, "*", "RLYACK", fwd);
    encolarFwd(frame);                          // jitter anti-colision NO bloqueante
    registrar("RELAY-ACK: para "+destinoO+" reenviado (saltos restantes "+String(ttl-1)+")");
  }
}

// Recibe un RLYACKD (ACK dirigido al origen). payload = origMsgId|ackId|ttl
void manejarRelayAckEntrega(const String& de, const String& payload){
  String p[3]; int np=loraSeparar(payload,'|',p,3);
  if(np<3){ registrarNivel(1,"RLYACKD: formato invalido"); return; }
  String origMsgId=p[0], ackId=p[1];
  if(yaVisto(ackId)) return;
  marcarVisto(ackId);
  confirmarRelay(origMsgId, de);
}

// Timeout del pendiente de relay (desde el loop): si no llega el ACK punta a punta
void gestionarRelayPend(){
  if(!relayPendActivo) return;
  if(millis()-relayPendMs > RELAY_ACK_TIMEOUT){
    relayPendActivo=false;
    registrarNivel(1, "LoRa: "+relayPendDesc+" sin confirmacion de relay (sin ACK punta a punta)");
  }
}

// Resuelve la confirmacion (ACK) de los MENSAJES de chat enviados. Trabaja por
// mensaje (no uno global): cada msg_env pendiente tiene su propio timeout, y un
// ACK recibido confirma el pendiente mas antiguo (FIFO). Asi, con conversaciones
// largas, CADA enviado sin confirmar termina en naranja (no solo el primero).
void gestionarAckChat(){
  // 1) Confirmacion: un ACK recibido confirma el enviado mas antiguo aun pendiente
  if(ackRecibido && !cmdPendActivo){
    ackRecibido=false; esperandoAck=false;
    for(int i=0;i<bufEventoCant;i++){
      int idx=evIdx(i);   // de viejo a nuevo
      EventoLoRa& e=bufferEventos[idx];
      if(e.tipo=="msg_env" && e.estadoMsg==1){
        e.estadoMsg=2;                                   // confirmado
        if(idx==ultMsgEnvIdx) ultEnvioResultado=2;
        break;
      }
    }
  }
  // 2) Timeout por mensaje: todo enviado pendiente que supere el tiempo -> naranja
  for(int i=0;i<bufEventoCant;i++){
    int idx=evIdx(i);
    EventoLoRa& e=bufferEventos[idx];
    if(e.tipo=="msg_env" && e.estadoMsg==1 && (millis()-e.tsEnvio) > ACK_TIMEOUT){
      e.estadoMsg=3;                                      // sin confirmacion (naranja)
      if(idx==ultMsgEnvIdx) ultEnvioResultado=3;
    }
  }
}

// Ejecuta en el LOOP los pedidos que vienen de la tarea web (TX LoRa y borrar
// chat), para no tocar la radio ni bufferEventos desde el handler asincrono.
void gestionarWebTx(){
  if(webBorrarChat){
    webBorrarChat=false;
    for(int i=0;i<MAX_EVENTOS;i++) bufferEventos[i]=EventoLoRa();
    bufEventoIdx=0; bufEventoCant=0; msgNuevos=0; comunicacionVista=true;
    ultMsgEnvIdx=-1; ultEnvioResultado=0;
    registrar("Chat: historial borrado por el usuario");
  }
  if(!webTxPend) return;
  webTxPend=false;
  enviarLoRaComando(webTxDest, webTxCmd, webTxArg);
  if(webTxCmd=="MSG"){
    int idx=agregarEventoMsg("msg_env", "Yo -> "+webTxDest, webTxArg, false, 0, 0);
    bufferEventos[idx].estadoMsg=1; bufferEventos[idx].tsEnvio=millis();
    ultMsgEnvIdx=idx;
    esperandoAck=true; ackRecibido=false; ackEnviadoMs=millis(); ultEnvioResultado=1;
  }
}

// Vencimiento del temporizador de rele: al cumplirse el tiempo, cambia al estado opuesto
void gestionarReleTimer(){
  if(!releTimerActivo) return;
  if((int32_t)(millis()-releTimerVenceMs) >= 0){
    digitalWrite(RELE_PIN, releTimerEstadoFinal);
    releTimerActivo=false;
    registrar("RELE: temporizador vencido, rele cambiado de estado");
  }
}

// Encola un comando para envio con reintento + ACK. El envio real y los
// reintentos los maneja gestionarReintentoCmd() desde el loop (NO bloquea la web).
bool encolarCmdLoRa(const String& destino, const String& comando, const String& arg){
  if(!loraOk) return false;
  if(cmdPendActivo){   // ya hay un comando en vuelo: no lo pisamos (se perderia con su reintento)
    registrarNivel(1,"LoRa: comando descartado, hay otro en curso ("+cmdPendDesc+")");
    return false;
  }
  String cuerpo = cfg.miId+"#"+destino+"#"+cfg.loraToken+"#"+comando+"#"+arg;
  uint16_t crc = crc16(cuerpo);
  cmdPendFrame    = cuerpo + "#" + String(crc,HEX);
  cmdPendDest     = destino;
  cmdPendDesc     = comando + (arg.length()? ("/"+arg) : "");
  cmdPendCmd      = comando;
  cmdPendArg      = arg;
  cmdPendIntentos = 0;
  cmdPendProxMs   = 0;            // enviar en el proximo ciclo del loop
  ackRecibido     = false;
  esperandoAck    = true;
  ackEnviadoMs    = millis();
  cmdPendActivo   = true;         // se setea ULTIMO: el loop ya ve el frame listo
  return true;
}

// (Re)envia el comando pendiente desde el loop. Reenvia el MISMO frame hasta
// recibir ACK o agotar intentos. El receptor descarta los duplicados por CRC.
void gestionarReintentoCmd(){
  if(!cmdPendActivo) return;
  if(ackRecibido){
    cmdPendActivo = false; esperandoAck = false; ackRecibido = false;   // consumir el ACK aqui
    registrar("LoRa: CMD "+cmdPendDesc+" entregado (ACK de "+cmdPendDest+")");
    return;
  }
  if(millis() < cmdPendProxMs) return;
  if(cmdPendIntentos >= CMD_MAX_INTENTOS){
    cmdPendActivo = false; esperandoAck = false;
    if(cmdPendCmd=="CMD" || cmdPendCmd=="ALARMA_ON" || cmdPendCmd=="ALARMA_OFF"){
      registrarNivel(1, "LoRa: "+cmdPendDesc+" sin ACK directo; escalando a relay");
      broadcastRelay(cmdPendDest, cmdPendCmd, cmdPendArg);
    } else {
      registrarNivel(1, "LoRa: "+cmdPendDesc+" SIN ACK tras "+String(CMD_MAX_INTENTOS)+" intentos");
    }
    return;
  }
  cmdPendIntentos++;
  LoRa.beginPacket(); LoRa.print(cmdPendFrame); LoRa.endPacket();
  LoRa.receive();
  cmdPendProxMs = millis() + CMD_REINTENTO_MS;
  DBGF("LoRa: CMD %s intento %d/%d\n", cmdPendDesc.c_str(), cmdPendIntentos, CMD_MAX_INTENTOS);
}

uint32_t ultimoConteoNotif = 0;   // para detectar si llegaron mas mensajes

void gestionarNotifMensajes(){
  // Si no hay nada nuevo o ya se vio, apagar cualquier notif y salir
  if(msgNuevos==0 || comunicacionVista){
    if(mostrandoNotif){ mostrandoNotif=false; ultimoConteoNotif=0; }
    return;
  }
  if(estadoAlarma==AL_ALARMA) return;  // la alarma tiene prioridad

  uint32_t ahora = millis();

  // Si llego un mensaje NUEVO (el conteo cambio), forzar mostrar de nuevo
  bool hayNuevo = (msgNuevos != ultimoConteoNotif);

  if(!mostrandoNotif && (hayNuevo || ultimaNotifMs==0 || ahora-ultimaNotifMs > 300000)){
    mostrandoNotif = true;
    notifDesdeMs = ahora;
    ultimaNotifMs = ahora;
    ultimoConteoNotif = msgNuevos;   // recordamos cuantos mostramos
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_ncenB10_tr);
    u8g2.drawStr(0,26,"Mensajes LoRa");
    char l[24]; snprintf(l,sizeof(l),"%lu nuevos",msgNuevos);
    u8g2.setFont(u8g2_font_9x15_tr); u8g2.drawStr(0,50,l);
    u8g2.sendBuffer();
  }
  if(mostrandoNotif && ahora-notifDesdeMs > 3000){
    mostrandoNotif = false;
  }
}

void procesarMensajeLoRa(const String& msg){
  String c[6];
  int n = loraSeparar(msg, '#', c, 6);
 if(n!=6){ loraRechazados++; DBGLN("LoRa RECHAZADO: formato"); registrarNivel(1, "LoRa rechazado: formato incorrecto"); return; }
  String de=c[0], para=c[1], auth=c[2], comando=c[3], arg=c[4], crcRx=c[5];
  if(para != cfg.miId && para != "*"){ loraRechazados++; DBGLN("LoRa IGNORADO: no es para mi"); registrarNivel(1, "LoRa ignorado: no es para mi"); return; }
  // Nota de seguridad: este token NO autentica de verdad (viaja en claro en la trama; ver la
  // definicion de loraToken). Es un filtro anti-interferencia, aceptado para este proyecto.
  if(auth != cfg.loraToken){ loraRechazados++; DBGLN("LoRa RECHAZADO: token"); registrarNivel(1, "LoRa rechazado: token invalido de "+de); return; }
  String cuerpo = de+"#"+para+"#"+auth+"#"+comando+"#"+arg;
  uint16_t crcCalc = crc16(cuerpo);
  uint16_t crcArch = (uint16_t)strtol(crcRx.c_str(),NULL,16);
  if(crcCalc != crcArch){ loraRechazados++; DBGLN("LoRa RECHAZADO: checksum"); registrarNivel(1, "LoRa rechazado: checksum de "+de); return; }
  loraAceptados++;
  // Enrutado de malla ANTES del log generico: los frames de relay se reenvian
  // muchas veces y los duplicados se descartan en silencio (cada manejador
  // registra solo lo relevante). Asi no se spamea el log en cada salto/rebote.
  if(comando=="RLY"){     manejarRelayBroadcast(de, arg);   return; }
  if(comando=="RLYD"){    manejarRelayEntrega(de, arg);     return; }
  if(comando=="RLYACK"){  manejarRelayAckBroadcast(de, arg); return; }
  if(comando=="RLYACKD"){ manejarRelayAckEntrega(de, arg);   return; }
  registrar("LoRa recibido de "+de+": "+comando);
  // Dedup: si es EXACTAMENTE el mismo frame aceptado recien (<2s), es un reintento
  // del emisor. Reenviamos el ACK (para que deje de reintentar) pero NO re-ejecutamos.
  bool duplicado = (crcCalc==ultCrcAceptado) && (millis()-ultCrcMs < 2000);
  ultCrcAceptado = crcCalc; ultCrcMs = millis();
  if(duplicado && comando!="ACK"){
    enviarAckLoRa(de);
    DBGLN("LoRa: frame duplicado (reintento), ACK reenviado sin re-ejecutar");
    return;
  }
  String resultado = "";
  if(comando=="IR"){ resultado = ejecutarComandoIR(arg); }
  else if(comando=="ALARMA_ON"){ cfg.alarmaActiva=true; guardarConfig(); resultado="alarma activada"; enviarAckLoRa(de); }
  else if(comando=="ALARMA_OFF"){ cfg.alarmaActiva=false; guardarConfig(); resultado="alarma desactivada"; enviarAckLoRa(de); }
  else if(comando=="MSG"){
    resultado="mensaje: "+arg;
    ultimoLoRaMsg = de+": "+arg; ultimoLoRaMsgMs = millis();   // solo mensajes recibidos van al OLED
    agregarEventoMsg("msg", de+" -> Yo", arg, true, ultimoRSSI, ultimoSNR);
    // Confirmar recepcion al emisor (ACK)
    delay(50);
    String cuerpo = cfg.miId+"#"+de+"#"+cfg.loraToken+"#ACK#ok";
    uint16_t crc=crc16(cuerpo);
    LoRa.beginPacket(); LoRa.print(cuerpo+"#"+String(crc,HEX)); LoRa.endPacket();
    LoRa.receive();
  }
  else if(comando=="ESTADO"){ responderEstado(de); resultado="estado enviado"; }
  else if(comando=="ESTADO_RESP"){ agregarEvento("estado", de+": "+arg); resultado="estado recibido"; }  // <-- si nos responden
  else if(comando=="EMERGENCIA"){
    agregarEvento("emergencia", "INCENDIO en "+de);
    registrarAlertaIncendio(de);        // agrega/refresca la alerta de ese nodo
    resultado="emergencia";
  }
  else if(comando=="EMERGENCIA_FIN"){
    // El nodo de origen aviso que su incendio ceso: quitamos su alerta al instante
    if(quitarAlertaIncendio(de)) agregarEvento("estado", "Incendio en "+de+" finalizado");
    resultado="fin de emergencia";
  }
  else if(comando=="CMD"){
    dispararReglaLoRa(arg);   // arg = nombre del comando personalizado
    resultado="comando personalizado: "+arg;
    agregarEventoMsg("msg", de+" -> Yo", "ejecuto CMD: "+arg, true, ultimoRSSI, ultimoSNR);
    enviarAckLoRa(de);        // confirmar recepcion al emisor
  }
  else if(comando=="ACK"){ ackRecibido=true; esperandoAck=false; resultado="ack recibido"; }
  else { resultado="comando desconocido"; }
  DBGF("LoRa ACEPTADO de %s: %s -> %s\n", de.c_str(), comando.c_str(), resultado.c_str());
}
void procesarLoRa(){
  if(!loraOk) return;
  int packetSize = LoRa.parsePacket();
  if(packetSize){
    ultimoRSSI = LoRa.packetRssi();   // RSSI del paquete recien recibido
    ultimoSNR = LoRa.packetSnr();     // SNR del paquete
    String msg="";
    while(LoRa.available()) msg += (char)LoRa.read();
    DBGLN("LoRa recibido: " + msg);
    procesarMensajeLoRa(msg);
  }
}

DateTime obtenerHora();
void setearHora(int y,int mo,int d,int h,int mi,int s);
bool horaValida();

// Sincroniza con NTP usando el offset de config. Devuelve true si logro.
bool sincronizarNTPconfig(){
  if(modoRed != MODO_STA) return false;   // solo con internet
  configTime(cfg.tzOffset*3600, 0, "pool.ntp.org");
  struct tm ti;
  if(!getLocalTime(&ti, 10000)){ registrarNivel(1, "NTP no respondio"); return false; }
  setearHora(ti.tm_year+1900, ti.tm_mon+1, ti.tm_mday, ti.tm_hour, ti.tm_min, ti.tm_sec);
  DBGLN("Hora sincronizada por NTP");
  return true;
}

// --- Sistema de Registro (log) ---
const char* LOG_PATH = "/ESP32_config/registro.txt";
const char* LOG_OLD_PATH = "/ESP32_config/registro_old.txt";
const uint32_t LOG_MAX_BYTES = 48000;   // ~48 KB: al superarlo, el log se rota a _old y se arranca uno nuevo
// Buffer RAM (fallback sin SD): ultimas 30 lineas, circular
String logRAM[30];
int logRAMidx = 0, logRAMcant = 0;

// --- Buffer de log INFO en RAM ---
// Las lineas INFO (acciones de automatismo, mensajes LoRa, etc.) se acumulan
// aqui y se vuelcan a la SD por lotes. Asi NO se escribe la SD en cada accion,
// evitando el "clic" del buzzer (GPIO13 compartido con SD_CS). Las lineas
// WARN/ERROR, por ser importantes y poco frecuentes, siguen yendo a la SD al
// instante.
String logPend[40];
int logPendCant = 0;
uint32_t ultFlushLog = 0;
const uint32_t FLUSH_LOG_INTERVALO = 120000;  // volcar el log INFO a la SD cada 2 min: menos accesos SD => el buzzer "clickea" mucho menos seguido (los WARN/ERROR siguen al instante)

// Obtiene la hora del modulo RTC fisico si esta, o del reloj interno de la ESP32 si no.
DateTime obtenerHora(){
  if(rtcOk){
    return rtc.now();               // modulo fisico
  } else {
    // Reloj interno de la ESP32 (se setea por NTP o manual; se pierde al reiniciar)
    time_t ahora = time(nullptr);
    struct tm* t = localtime(&ahora);
    return DateTime(t->tm_year+1900, t->tm_mon+1, t->tm_mday, t->tm_hour, t->tm_min, t->tm_sec);
  }
}
// Setea la hora en la fuente disponible (fisico o interno)
void setearHora(int y,int mo,int d,int h,int mi,int s){
  if(rtcOk){
    rtc.adjust(DateTime(y,mo,d,h,mi,s));
  } else {
    struct tm t = {0};
    t.tm_year=y-1900; t.tm_mon=mo-1; t.tm_mday=d; t.tm_hour=h; t.tm_min=mi; t.tm_sec=s;
    time_t tt = mktime(&t);
    struct timeval tv = { tt, 0 };
    settimeofday(&tv, nullptr);      // setea el reloj interno de la ESP32
  }
}
// ¿Tenemos una hora valida? (fisico presente, o interno ya seteado)
bool horaValida(){
  if(rtcOk) return true;
  return time(nullptr) > 1700000000;   // ~2023: si es mayor, el interno ya fue seteado
}

void resyncPeriodico(){
  if(!cfg.ntpAuto) return;                 // actualizacion automatica desactivada
  if(modoRed!=MODO_STA) return;            // solo con internet
  if(millis()-ultResyncNTP < RESYNC_INTERVALO) return;
  ultResyncNTP = millis();
  if(sincronizarNTPconfig()) registrar("Hora resincronizada por NTP (periodico)");
}

// Sincroniza la hora por NTP UNA vez por arranque, un rato despues de bootear y
// conectarse, para dar tiempo a que el WiFi y el DNS esten listos.
void ntpBootSync(){
  static bool hecho=false;
  static uint32_t ultIntento=0;
  if(hecho) return;
  if(!cfg.ntpAuto){ hecho=true; return; }     // respeta el ajuste de hora automatica
  if(modoRed!=MODO_STA) return;               // solo con internet (en modo AP nunca)
  if(millis() < 25000) return;                // tiempo prudente tras el arranque
  if(ultIntento!=0 && millis()-ultIntento < 60000) return;   // si fallo, reintentar como mucho cada 60s
  ultIntento=millis();
  if(sincronizarNTPconfig()){ hecho=true; ultResyncNTP=millis(); registrar("Hora actualizada por NTP (arranque)"); }
}

String timestampLog(){
  if(!horaValida()) return "----/--/-- --:--:--";
  DateTime now=obtenerHora();
  char b[24]; snprintf(b,sizeof(b),"%04d/%02d/%02d %02d:%02d:%02d",
    now.year(),now.month(),now.day(),now.hour(),now.minute(),now.second());
  return String(b);
}

// Guarda un evento de alarma en el historial RAM (ultimos 5, circular).
void registrarEventoAlarma(const String& razon){
  strlcpy(histAlarma[histAlarmaPos].ts, timestampLog().c_str(), sizeof(histAlarma[histAlarmaPos].ts));
  strlcpy(histAlarma[histAlarmaPos].razon, razon.c_str(), sizeof(histAlarma[histAlarmaPos].razon));
  histAlarmaPos = (histAlarmaPos + 1) % 5;
  if(histAlarmaN < 5) histAlarmaN++;
}

// Dia absoluto aproximado (monotono) para comparar antiguedad de ~1 año sin libs de fecha.
long diaAbsLog(int y,int m,int d){ return (long)y*372 + (long)m*31 + d; }

// Rota el log actual a _old (pisando el _old anterior) y arranca uno nuevo.
// Es un simple rename: no lee ni reescribe el archivo (antes recortarLog leia todo
// el log a un String, lo que causaba el "tipido" largo del buzzer y quedarse sin RAM).
void rotarLog(){
  SdLock _sd;
  if(SD.exists(LOG_OLD_PATH)) SD.remove(LOG_OLD_PATH);
  SD.rename(LOG_PATH, LOG_OLD_PATH);   // el registro.txt nuevo se crea en el proximo append
}

// Borra un archivo de log si su PRIMERA linea (la mas vieja) tiene mas de ~1 año.
void purgarLogSiViejo(const char* path){
  SdLock _sd;
  if(!SD.exists(path)) return;
  if(!horaValida()) return;                  // sin hora confiable no juzgamos antiguedad
  File f=SD.open(path,FILE_READ); if(!f) return;
  String primera=f.readStringUntil('\n'); f.close();
  primera.trim();
  if(primera.length()<10 || primera.startsWith("----")) return;   // sin fecha valida al inicio
  int y=primera.substring(0,4).toInt();
  int mo=primera.substring(5,7).toInt();
  int d=primera.substring(8,10).toInt();
  if(y<2020 || mo<1 || mo>12 || d<1 || d>31) return;
  DateTime now=obtenerHora();
  if(diaAbsLog(now.year(),now.month(),now.day()) - diaAbsLog(y,mo,d) > 372) SD.remove(path);
}

// Elimina los logs (actual y _old) con mas de ~1 año de antiguedad.
void purgarLogsViejos(){
  if(!sdOk) return;
  purgarLogSiViejo(LOG_PATH);
  purgarLogSiViejo(LOG_OLD_PATH);
}

// Monta la SD a SD_FREQ (25 MHz); si la tarjeta/cableado no lo banca, reintenta a 4 MHz (seguro).
// Un bus mas rapido acelera mucho el indexado de carpetas (antes ~100 ms por archivo a 4 MHz).
bool sdBegin(){
  if(SD.begin(SD_CS, sdSPI, SD_FREQ)) return true;
  SD.end();
  return SD.begin(SD_CS, sdSPI, 4000000);   // 4 MHz: modo seguro
}

// Abre el log para agregar. Si el open falla con sdOk==true, lo mas probable es que
// el montaje quedo rancio tras un cambio de tarjeta en caliente: re-montamos limpio
// (SD.end + SD.begin) y reintentamos. Si tampoco hay tarjeta usable, sdOk pasa a false
// para que el resto del sistema lo refleje y el proximo verificarSD la vuelva a chequear.
// El llamador debe tener tomado el SdLock. No registra nada (evita recursion de log).
File abrirLogAppend(){
  File f=SD.open(LOG_PATH,FILE_APPEND);
  if(!f){
    SD.end();
    if(sdBegin()){ if(!SD.exists(CFG_DIR)) SD.mkdir(CFG_DIR); f=SD.open(LOG_PATH,FILE_APPEND); }
    else sdOk=false;
  }
  return f;
}

// Vuelca a la SD, de una sola vez, todas las lineas INFO acumuladas en RAM.
// Un unico open/append/close = un solo acceso SPI = un solo "clic" del buzzer
// para muchas lineas, en lugar de uno por accion.
void flushLogPend(){
  if(logPendCant==0) return;
  if(!sdOk){ logPendCant=0; return; }   // sin SD no hay donde volcar
  SdLock _sd;
  if(!SD.exists(CFG_DIR)) SD.mkdir(CFG_DIR);
  uint32_t sz=0;
  File f=abrirLogAppend();
  if(f){ for(int i=0;i<logPendCant;i++) f.println(logPend[i]); sz=f.size(); f.close(); }
  logPendCant=0;
  ultFlushLog=millis();
  if(sz>=LOG_MAX_BYTES) rotarLog();   // si quedo grande, rotar a _old y empezar uno nuevo
}

// Niveles: 0=INFO, 1=WARN, 2=ERROR
void registrarNivel(uint8_t nivel, const String& evento){
  if(!cfg.registroActivo) return;
  const char* pref = (nivel==2) ? "[ERROR] " : (nivel==1) ? "[WARN] " : "[INFO] ";
  String linea = timestampLog() + " " + pref + evento;
  DBGLN(linea);

  if(sdOk){
    if(nivel>=1){
      SdLock _sd;
      // WARN/ERROR: importantes y poco frecuentes -> a la SD al instante.
      // Volcamos primero lo pendiente para conservar el orden cronologico.
      flushLogPend();
      if(!SD.exists(CFG_DIR)) SD.mkdir(CFG_DIR);
      uint32_t sz=0;
      File f=abrirLogAppend();
      if(f){ f.println(linea); sz=f.size(); f.close(); }
      if(sz>=LOG_MAX_BYTES) rotarLog();
    } else {
      // INFO (acciones de automatismo, LoRa, etc.): se acumula en RAM y se
      // vuelca por lotes (ver flushLogPend / bucle principal). Sin clic por accion.
      if(logPendCant>=40) flushLogPend();   // buffer lleno: volcar ya
      logPend[logPendCant++]=linea;
    }
  } else {
    logRAM[logRAMidx]=linea;
    logRAMidx=(logRAMidx+1)%30;
    if(logRAMcant<30) logRAMcant++;
  }
}
// Wrapper para no romper las llamadas existentes (siguen siendo INFO)
void registrar(const String& evento){ registrarNivel(0, evento); }

// Cargar credenciales WiFi desde flash
void cargarWiFiFlash(){
  prefs.begin("wifi", true);
  cantRedes = prefs.getInt("cantRedes", 0);
  if(cantRedes>5) cantRedes=5;
  for(int i=0;i<cantRedes;i++){
    redes[i].ssid = prefs.getString(("ssid"+String(i)).c_str(), "");
    redes[i].pass = prefs.getString(("pass"+String(i)).c_str(), "");
    redes[i].manual = prefs.getBool(("man"+String(i)).c_str(), false);
    redes[i].ip   = prefs.getString(("ip"+String(i)).c_str(), "");
    redes[i].gw   = prefs.getString(("gw"+String(i)).c_str(), "");
    redes[i].mask = prefs.getString(("mask"+String(i)).c_str(), "");
    redes[i].dns  = prefs.getString(("dns"+String(i)).c_str(), "");
  }
  forzarAP = prefs.getBool("forzarAP", false);
  apSufijo = prefs.getString("apSufijo", "");
  prefs.end();
  if(apSufijo.length()==0){
    char buf[6]; snprintf(buf,sizeof(buf),"%04d",(int)(esp_random()%10000));
    apSufijo=String(buf);
    prefs.begin("wifi",false); prefs.putString("apSufijo",apSufijo); prefs.end();
  }
}
void guardarWiFiFlash(){
  prefs.begin("wifi", false);
  prefs.putInt("cantRedes", cantRedes);
  for(int i=0;i<cantRedes;i++){
    prefs.putString(("ssid"+String(i)).c_str(), redes[i].ssid);
    prefs.putString(("pass"+String(i)).c_str(), redes[i].pass);
    prefs.putBool(("man"+String(i)).c_str(), redes[i].manual);
    prefs.putString(("ip"+String(i)).c_str(), redes[i].ip);
    prefs.putString(("gw"+String(i)).c_str(), redes[i].gw);
    prefs.putString(("mask"+String(i)).c_str(), redes[i].mask);
    prefs.putString(("dns"+String(i)).c_str(), redes[i].dns);
  }
  prefs.putBool("forzarAP", forzarAP);
  prefs.end();
}
// Aviso grande de reinicio en el OLED (para acciones fisicas: boton, automatismo)
void pantallaReiniciando(const char* motivo){
  u8g2.clearBuffer();
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_6x12_tr);   // mas chico: "REINICIANDO" entra sin pasarse del ancho
  { const char* t="REINICIANDO"; int w=u8g2.getStrWidth(t); u8g2.drawStr((128-w)/2,24,t); }
  if(motivo && motivo[0]){ int w=u8g2.getStrWidth(motivo); u8g2.drawStr((128-w)/2,42,motivo); }
  u8g2.sendBuffer();
}
// Fuerza el modo AP en el proximo arranque y reinicia (boton BOOT o regla de automatismo).
// Asi se puede recuperar el acceso sin entrar antes al portal.
void forzarModoAPyReiniciar(const String& origen){
  forzarAP = true; guardarWiFiFlash();
  registrarNivel(1, "WiFi: modo AP forzado ("+origen+")");   // WARN: se escribe a la SD al instante
  pantallaReiniciando("Modo AP forzado");
  delay(1200);
  ESP.restart();
}
// Agrega una red como la mas reciente (al principio de la lista)
void agregarRed(const String& ssid, const String& pass){
  // Si ya existe, la quitamos primero (para reponerla como mas reciente)
  for(int i=0;i<cantRedes;i++){
    if(redes[i].ssid==ssid){
      for(int k=i;k<cantRedes-1;k++) redes[k]=redes[k+1];
      cantRedes--; break;
    }
  }
  // Desplazamos todo hacia abajo y ponemos la nueva al principio
  if(cantRedes>=5) cantRedes=4;   // si esta llena, descartamos la mas vieja
  for(int i=cantRedes;i>0;i--) redes[i]=redes[i-1];
  redes[0]=RedWiFi(); redes[0].ssid=ssid; redes[0].pass=pass;   // slot nuevo: sin config manual heredada
  cantRedes++;
  guardarWiFiFlash();
}

String motivoReset(){
  esp_reset_reason_t r = esp_reset_reason();
  switch(r){
    case ESP_RST_POWERON:  return "encendido normal";
    case ESP_RST_SW:       return "reinicio por software";
    case ESP_RST_PANIC:    return "PANIC (crash de software)";
    case ESP_RST_INT_WDT:  return "watchdog de interrupcion";
    case ESP_RST_TASK_WDT: return "watchdog de tarea (cuelgue)";
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "BROWNOUT (bajo voltaje)";
    case ESP_RST_DEEPSLEEP:return "salida de deep sleep";
    default:               return "desconocido";
  }
}
// ¿El reinicio fue por un crash/cuelgue (y no un apagado o reinicio normal)?
bool resetFueCrash(esp_reset_reason_t r){
  return (r==ESP_RST_PANIC || r==ESP_RST_INT_WDT || r==ESP_RST_TASK_WDT ||
          r==ESP_RST_WDT   || r==ESP_RST_BROWNOUT);
}
const char* faseTexto(uint8_t f){
  switch(f){
    case FASE_SETUP:  return "arranque";
    case FASE_LOOP:   return "loop (inactivo)";
    case FASE_LORA:   return "LoRa";
    case FASE_REGLAS: return "reglas / automatismo";
    case FASE_ALARMA: return "alarma / sensores";
    case FASE_SD:     return "acceso a microSD";
    case FASE_OLED:   return "pantalla OLED";
    default:          return "desconocida";
  }
}
// Actualiza las migas de pan en RAM RTC y alimenta el watchdog. Barato.
void diagLatido(uint8_t fase){
  rtcDiag.fase = fase;
  rtcDiag.uptimeSeg = millis()/1000;
  uint32_t fh = ESP.getFreeHeap();
  if(fh < rtcDiag.minHeap) rtcDiag.minHeap = fh;
  esp_task_wdt_reset();   // inofensivo si el watchdog no esta activo
}
// En el arranque: si el reinicio anterior fue anormal y habia datos previos,
// deja un archivo error_<fecha>-HH-MM-SS.txt en la SD. Luego reinicia rtcDiag.
void escribirErrorCrash(){
  esp_reset_reason_t r = esp_reset_reason();
  bool magicOk = (rtcDiag.magic == RTC_DIAG_MAGIC);
  if(!magicOk){ rtcDiag.magic=RTC_DIAG_MAGIC; rtcDiag.bootCount=0; rtcDiag.minHeap=ESP.getFreeHeap(); }

  if(magicOk && resetFueCrash(r) && sdOk){
    char fname[72];
    if(horaValida()){
      DateTime now=obtenerHora();
      snprintf(fname,sizeof(fname),"/ESP32_errores/error_%04d-%02d-%02d-%02d-%02d-%02d.txt",
        now.year(),now.month(),now.day(),now.hour(),now.minute(),now.second());
    } else {
      snprintf(fname,sizeof(fname),"/ESP32_errores/error_sinhora_%lu.txt",(unsigned long)rtcDiag.bootCount);
    }
    SdLock _sd;
    if(!SD.exists("/ESP32_errores")) SD.mkdir("/ESP32_errores");
    File f=SD.open(fname,FILE_WRITE);
    if(f){
      f.println("=== Reinicio anormal detectado ===");
      f.println("Motivo: "+motivoReset());
      f.println("Firmware: "+String(FW_VERSION));
      f.println("Arranque Nro: "+String(rtcDiag.bootCount));
      f.println("Uptime de la corrida anterior: "+String(rtcDiag.uptimeSeg)+" s");
      f.println("Ultima fase conocida: "+String(faseTexto(rtcDiag.fase)));
      f.println("Heap minimo de la corrida anterior: "+String(rtcDiag.minHeap)+" bytes");
      f.println("Heap libre ahora: "+String(ESP.getFreeHeap())+" bytes");
      f.println("");
      f.println("Las lineas previas al crash (con marca de tiempo) estan en el registro");
      f.println("persistente de la SD: /ESP32_config/registro.txt");
      f.println("");
      f.println("Nota: para un backtrace simbolico, decodificar el volcado serie del crash");
      f.println("en la PC con el ESP Exception Decoder / addr2line contra el .elf de esta version.");
      f.close();
      registrarNivel(2, "Reinicio anormal registrado en "+String(fname));
    }
  }
  // Nueva corrida
  rtcDiag.bootCount++;
  rtcDiag.uptimeSeg = 0;
  rtcDiag.fase = FASE_SETUP;
  rtcDiag.minHeap = ESP.getFreeHeap();
}

// Serializa las condiciones para el checksum
String reglaCuerpo(const Regla& r){
  String s="nombre:"+r.nombre+"\nactiva:"+String(r.activa?1:0)+"\n";
  s+="disparador:"+r.dispTipo+"|"+r.dispParam+"\n";
  s+="operador:"+r.operador+"\n";
  for(int i=0;i<r.cantCond;i++){
    s+="condicion:"+r.cond[i].tipo+"|"+r.cond[i].p1+"|"+r.cond[i].p2+"|"+r.cond[i].p3+"|"+(r.cond[i].negada?"negada":"no_negada")+"\n";
  }
  s+="accion:"+r.accTipo+"|"+r.accParam+"\n";
  s+="sinsd:"+String(r.sinSD?1:0)+"\n";
  s+="evento:"+String(r.evento?1:0)+"\n";
  s+="creada:"+String(r.creada)+"\n";
  return s;
}

bool guardarRegla(const Regla& r){
  if(!sdOk) return false;
  SdLock _sd;
  if(!SD.exists(REGLAS_DIR)) SD.mkdir(REGLAS_DIR);
  String cuerpo = reglaCuerpo(r);
  uint16_t crc = crc16(cuerpo);
  File f=SD.open((String(REGLAS_DIR)+"/"+r.id+".txt").c_str(), FILE_WRITE);
  if(!f) return false;
  f.println("#REGLA v1");
  f.print(cuerpo);
  f.println("crc:"+String(crc,HEX));
  f.println("#FIN-REGLA");
  f.close();
  return true;
}

// Parsea el CUERPO de una regla (lineas clave:valor, sin markers ni crc) a la estructura.
// Lo usan tanto leerRegla (desde SD) como la carga de reglas fijadas en memoria interna.
bool parseReglaDesdeTexto(const String& id, const String& cuerpo, Regla& r){
  r.id=id; r.cantCond=0; r.activa=false; r.sinSD=false; r.evento=false; r.creada=0;
  int ini=0; int len=cuerpo.length();
  while(ini<len){
    int nl=cuerpo.indexOf('\n',ini); if(nl<0) nl=len;
    String l=cuerpo.substring(ini,nl); l.trim(); ini=nl+1;
    if(l.length()==0) continue;
    if(l.startsWith("nombre:")) r.nombre=l.substring(7);
    else if(l.startsWith("activa:")) r.activa=(l.substring(7).toInt()==1);
    else if(l.startsWith("sinsd:")) r.sinSD=(l.substring(6).toInt()==1);
    else if(l.startsWith("evento:")) r.evento=(l.substring(7).toInt()==1);
    else if(l.startsWith("creada:")){ r.creada=(uint32_t)strtoul(l.substring(7).c_str(),NULL,10); if(r.creada>reglaCreadaMax) reglaCreadaMax=r.creada; }
    else if(l.startsWith("disparador:")){ String d=l.substring(11); int b=d.indexOf('|'); r.dispTipo=d.substring(0,b); r.dispParam=d.substring(b+1); }
    else if(l.startsWith("operador:")) r.operador=l.substring(9);
    else if(l.startsWith("condicion:") && r.cantCond<5){
      String c=l.substring(10); String parts[5]; int n=0,pini=0;
      for(int i=0;i<=(int)c.length()&&n<5;i++){ if(i==(int)c.length()||c[i]=='|'){ parts[n++]=c.substring(pini,i); pini=i+1; } }
      r.cond[r.cantCond].tipo=parts[0]; r.cond[r.cantCond].p1=n>1?parts[1]:"";
      r.cond[r.cantCond].p2=n>2?parts[2]:""; r.cond[r.cantCond].p3=n>3?parts[3]:"";
      r.cond[r.cantCond].negada=(n>4 && parts[4]=="negada");
      r.cantCond++;
    }
    else if(l.startsWith("accion:")){ String a=l.substring(7); int b=a.indexOf('|'); r.accTipo=a.substring(0,b); r.accParam=a.substring(b+1); }
  }
  return true;
}

// Lee una regla de la SD y valida checksum. Devuelve true si OK.
bool leerRegla(const String& id, Regla& r){
  SdLock _sd;
  String path=String(REGLAS_DIR)+"/"+id+".txt";
  File f=SD.open(path,FILE_READ); if(!f) return false;
  bool ini=false,fin=false; String cuerpo="",crcLeido="";
  while(f.available()){
    String l=f.readStringUntil('\n'); l.trim();
    if(l=="#REGLA v1"){ ini=true; continue; }
    if(l=="#FIN-REGLA"){ fin=true; continue; }
    if(l.startsWith("crc:")){ crcLeido=l.substring(4); continue; }
    cuerpo+=l+"\n";
  }
  f.close();
  if(!ini||!fin) return false;
  if(crc16(cuerpo) != (uint16_t)strtol(crcLeido.c_str(),NULL,16)){ registrarNivel(1,"Regla "+id+": checksum invalido"); return false; }
  return parseReglaDesdeTexto(id, cuerpo, r);
}

// Cuenta cuantas reglas de la SD estan fijadas en memoria interna (sinSD),
// opcionalmente excluyendo un id (la que se esta editando).
int contarReglasSinSD(const String& excluir){
  if(!sdOk) return 0;
  SdLock _sd;
  int n=0;
  File dir=SD.open(REGLAS_DIR);
  if(!dir) return 0;
  File e=dir.openNextFile();
  while(e){
    if(!e.isDirectory()){
      String slug=slugDe(String(e.name()));
      if(slug!=excluir){ Regla r; if(leerRegla(slug,r) && r.sinSD) n++; }
    }
    e=dir.openNextFile();
  }
  dir.close();
  return n;
}

// Respalda en memoria interna (NVS) hasta 3 reglas marcadas sinSD, para que sigan
// corriendo si la SD falla o se retira y el nodo reinicia. Se llama tras recargar.
void sincronizarReglasNVS(){
  Preferences p; p.begin("reglasfx", false);
  int n=0;
  for(int i=0;i<cantReglasRAM && n<3;i++){
    if(reglasRAM[i].sinSD){
      String blob = reglasRAM[i].id + "\n" + reglaCuerpo(reglasRAM[i]);
      p.putString(("r"+String(n)).c_str(), blob);
      n++;
    }
  }
  p.putInt("cant", n);
  for(int i=n;i<3;i++) p.remove(("r"+String(i)).c_str());   // limpiar slots sobrantes
  p.end();
}

// Carga a RAM las reglas fijadas en memoria interna (cuando no hay SD).
void cargarReglasFijasNVS(){
  Preferences p; p.begin("reglasfx", true);
  int n=p.getInt("cant",0); if(n>3) n=3;
  for(int i=0;i<n && cantReglasRAM<MAX_REGLAS;i++){
    String blob=p.getString(("r"+String(i)).c_str(),"");
    int nl=blob.indexOf('\n');
    if(nl<0) continue;
    Regla r;
    if(parseReglaDesdeTexto(blob.substring(0,nl), blob.substring(nl+1), r)) reglasRAM[cantReglasRAM++]=r;
  }
  p.end();
}

// --- Gestion de reglas fijas directamente en NVS (crear/editar/borrar/listar SIN microSD) ---
// Operan solo sobre NVS (thread-safe), nunca sobre reglasRAM, para no competir con el loop.
// Leen hasta 3 reglas fijas de NVS a 'arr' (debe tener capacidad >=3); devuelve cuantas.
int leerFijasNVS(Regla* arr){
  Preferences p; p.begin("reglasfx", true);
  int n=p.getInt("cant",0); if(n>3) n=3; int m=0;
  for(int i=0;i<n;i++){
    String blob=p.getString(("r"+String(i)).c_str(),"");
    int nl=blob.indexOf('\n'); if(nl<0) continue;
    if(parseReglaDesdeTexto(blob.substring(0,nl), blob.substring(nl+1), arr[m])) m++;
  }
  p.end(); return m;
}
// Escribe 'n' reglas (<=3) a NVS, limpiando los slots sobrantes.
void escribirFijasNVS(Regla* arr, int n){
  if(n>3) n=3;
  Preferences p; p.begin("reglasfx", false);
  for(int i=0;i<n;i++) p.putString(("r"+String(i)).c_str(), arr[i].id + "\n" + reglaCuerpo(arr[i]));
  p.putInt("cant", n);
  for(int i=n;i<3;i++) p.remove(("r"+String(i)).c_str());
  p.end();
}
// Crea o edita una regla fija en NVS (sin SD). 0=ok, 1=limite(3 alcanzado), 2=no es sinSD.
int guardarReglaFijaNVS(Regla& rg, const String& editid){
  if(!rg.sinSD) return 2;
  Regla arr[3]; int n=leerFijasNVS(arr);
  if(editid.length()){ int w=0; for(int i=0;i<n;i++) if(arr[i].id!=editid) arr[w++]=arr[i]; n=w; }   // quitar la editada
  if(n>=3) return 1;
  // id unico entre las reglas fijas (equivale a idLibreRegla pero sobre NVS)
  String base=slugify(rg.nombre); String id=base; int k=2; bool clash=true;
  while(clash){ clash=false; for(int i=0;i<n;i++) if(arr[i].id==id){ clash=true; break; } if(clash) id=base+"-"+String(k++); }
  rg.id=id;
  if(rg.creada==0) rg.creada=++reglaCreadaMax;
  arr[n++]=rg;
  escribirFijasNVS(arr,n);
  return 0;
}
// Borra una regla fija de NVS por id. Devuelve true si existia.
bool eliminarReglaFijaNVS(const String& id){
  Regla arr[3]; int n=leerFijasNVS(arr); int w=0; bool found=false;
  for(int i=0;i<n;i++){ if(arr[i].id==id){ found=true; continue; } arr[w++]=arr[i]; }
  if(found) escribirFijasNVS(arr,w);
  return found;
}
// Activa/desactiva una regla fija de NVS por id. Devuelve true si existia.
bool toggleReglaFijaNVS(const String& id, bool activa){
  Regla arr[3]; int n=leerFijasNVS(arr); bool found=false;
  for(int i=0;i<n;i++) if(arr[i].id==id){ arr[i].activa=activa; found=true; }
  if(found) escribirFijasNVS(arr,n);
  return found;
}

// Carga las reglas a RAM. Se llama al arrancar y cuando cambian.
// Con SD: carga todas desde la SD y refresca el respaldo interno.
// Sin SD: carga las (hasta 3) reglas fijadas en memoria interna, para no quedar sin reglas.
void cargarReglasRAM(){
  cantReglasRAM = 0;
  for(int i=0;i<MAX_REGLAS;i++){ reglaPinBloqueoHasta[i]=0; tempCruceAnterior[i]=false; humoCruceAnterior[i]=false; periodicoUltMs[i]=0; }   // limpiar estado por-regla (los indices cambian)
  // Sin SD, o con una SD de OTRO nodo: corremos solo las reglas fijadas en memoria
  // interna (no las de la SD ajena) y NO tocamos el respaldo NVS.
  if(!sdOk || sdAjena){ cargarReglasFijasNVS(); DBGF("Reglas fijas (NVS) a RAM: %d\n", cantReglasRAM); return; }
  { SdLock _sd;
    File dir=SD.open(REGLAS_DIR);
    if(dir){
      File e=dir.openNextFile();
      while(e && cantReglasRAM<MAX_REGLAS){
        if(!e.isDirectory()){
          String slug=slugDe(String(e.name()));
          Regla r;
          if(leerRegla(slug,r)){ reglasRAM[cantReglasRAM++] = r; }
        }
        e=dir.openNextFile();
      }
      dir.close();
    }
  }
  sincronizarReglasNVS();   // mantener el respaldo interno al dia
  DBGF("Reglas cargadas a RAM: %d\n", cantReglasRAM);
}

// Busca una regla con disparador LORA que coincida con el comando, y la ejecuta
void dispararReglaLoRa(const String& nombreComando){
  // Normalizamos para comparar sin importar mayusculas ni espacios sobrantes
  String objetivo = nombreComando; objetivo.trim(); objetivo.toLowerCase();
  bool algunMatch = false;
  for(int i=0;i<cantReglasRAM;i++){
    Regla& r = reglasRAM[i];
    if(r.dispTipo!="LORA") continue;
    String rp = r.dispParam; rp.trim(); rp.toLowerCase();
    if(rp != objetivo) continue;
    algunMatch = true;
    if(!r.activa){
      registrar("AUTOM: regla LoRa '"+r.nombre+"' coincide pero esta DESACTIVADA");
      continue;
    }
    if(condicionesCumplen(r)){
      ejecutarAccion(r);
      registrar("AUTOM: regla LoRa '"+r.nombre+"' ejecutada por CMD "+nombreComando);
    } else {
      registrar("AUTOM: regla LoRa '"+r.nombre+"' - condiciones no cumplen");
    }
    // No hacemos break: podria haber varias reglas para el mismo comando
  }
  if(!algunMatch)
    registrar("AUTOM: CMD '"+nombreComando+"' recibido pero ninguna regla LoRa coincide");
}

// ¿Alguna regla en RAM usa temperatura (disparador o condicion)?
bool algunaReglaUsaTemp(){
  for(int i=0;i<cantReglasRAM;i++){
    if(reglasRAM[i].dispTipo=="TEMP") return true;
    for(int c=0;c<reglasRAM[i].cantCond;c++)
      if(reglasRAM[i].cond[c].tipo=="TEMP") return true;
  }
  return false;
}

// Lee la temperatura si la alarma o alguna regla la necesitan
uint32_t ultLecturaTemp = 0;
bool tempConvPend = false;       // hay una conversion DS18B20 en curso
uint32_t tempConvListaMs = 0;    // momento en que la conversion estara lista
void actualizarTemperatura(){
  bool necesaria = cfg.deteccionLocal || algunaReglaUsaTemp();
  if(!necesaria){ ultTemp=0; tempConvPend=false; return; }
  if(!tempConvPend){
    if(millis()-ultLecturaTemp < 2000) return;   // cada 2s alcanza
    ds.requestTemperatures();                     // no bloquea (setWaitForConversion(false))
    tempConvPend=true; tempConvListaMs=millis()+800;   // 12-bit ~750 ms; margen a 800
    return;
  }
  if((int32_t)(millis()-tempConvListaMs) < 0) return;   // conversion aun en curso, sin bloquear
  tempConvPend=false; ultLecturaTemp=millis();
  float t = ds.getTempCByIndex(0);
  if(t!=DEVICE_DISCONNECTED_C){ ultTemp=t; tempErrorReg=false; }
  else if(!tempErrorReg){ registrarNivel(1,"Sensor temperatura desconectado"); tempErrorReg=true; }
}

void avisoSensorDesconectado(){
  // Solo si la alarma esta activa, deteccion local activa, sensor de temp
  // desconectado, y no en alarma
  if(!cfg.alarmaActiva || !cfg.deteccionLocal || !tempErrorReg) return;
  if(estadoAlarma==AL_ALARMA) return;   // la alarma tiene prioridad
  // Pitido de 1s cada minuto
  if(millis()-ultPitidoDesc > 60000){
    ultPitidoDesc = millis();
    digitalWrite(BUZZER_PIN, HIGH);
    // Lo apagamos con un flag temporal (sin delay bloqueante)
    pitidoDescHasta = millis()+1000;
  }
}

// ¿Ya se disparo esta regla con esta marca? (anti-re-disparo)
bool yaDisparo(const String& id, const String& marca){
  String clave = id+":"+marca;
  for(int i=0;i<reglaUltDisparoCant;i++) if(reglaUltDisparo[i]==clave) return true;
  return false;
}
void marcarDisparo(const String& id, const String& marca){
  String clave = id+":"+marca;
  // Buscar si ya existe una entrada para este id y actualizarla
  for(int i=0;i<reglaUltDisparoCant;i++){
    if(reglaUltDisparo[i].startsWith(id+":")){ reglaUltDisparo[i]=clave; return; }
  }
  if(reglaUltDisparoCant<MAX_REGLAS) reglaUltDisparo[reglaUltDisparoCant++]=clave;
}

// Evalua una condicion individual. Devuelve true/false (ya con la negacion aplicada)
bool evalCondicion(const Condicion& c){
  bool resultado=false;
  DateTime now=obtenerHora();
  // Condiciones que dependen del reloj: sin hora valida fallan "cerradas" (no se
  // cumplen) aunque esten negadas, para no disparar a ciegas antes del NTP/RTC.
  if((c.tipo=="VENTANA_HORARIA"||c.tipo=="DIA_SEMANA") && !horaValida()) return false;

  if(c.tipo=="TEMP"){
    float valor = c.p2.toFloat();
    if(c.p1==">") resultado = (ultTemp > valor);
    else if(c.p1=="<") resultado = (ultTemp < valor);
    else if(c.p1==">=") resultado = (ultTemp >= valor);
    else if(c.p1=="<=") resultado = (ultTemp <= valor);
    else if(c.p1=="==") resultado = (abs(ultTemp-valor)<0.5);
  }
  else if(c.tipo=="RANGO_FECHA"){
    // p1=fecha inicio (YYYY-MM-DD), p2=fecha fin
    // Convertimos a numero comparable YYYYMMDD
    auto aNum=[](const String& f)->long{
      int y=f.substring(0,4).toInt(), m=f.substring(5,7).toInt(), d=f.substring(8,10).toInt();
      return (long)y*10000+m*100+d;
    };
    long hoy = (long)now.year()*10000 + now.month()*100 + now.day();
    resultado = (hoy >= aNum(c.p1) && hoy <= aNum(c.p2));
  }
  else if(c.tipo=="VENTANA_HORARIA"){
    // p1=inicio "HH:MM", p2=fin "HH:MM". Si inicio>fin, cruza la medianoche.
    if(horaValida()){
      int s = c.p1.substring(0,2).toInt()*60 + c.p1.substring(3,5).toInt();
      int e = c.p2.substring(0,2).toInt()*60 + c.p2.substring(3,5).toInt();
      int cur = now.hour()*60 + now.minute();
      resultado = (s<=e) ? (cur>=s && cur<e) : (cur>=s || cur<e);
    }
  }
  else if(c.tipo=="DIA_SEMANA"){
    // p1 = mascara de 7 chars (lunes..domingo), '1'=activo. Ej "1111100" = L-V.
    if(horaValida()){
      int dow = now.dayOfTheWeek();       // 0=domingo ... 6=sabado (RTClib)
      int idx = (dow==0) ? 6 : (dow-1);   // 0=lunes ... 6=domingo
      if(idx>=0 && idx<(int)c.p1.length()) resultado = (c.p1.charAt(idx)=='1');
    }
  }
  // (mas tipos en A3)

  return c.negada ? !resultado : resultado;
}

// ¿Se cumplen las condiciones segun el operador?
bool condicionesCumplen(const Regla& r){
  if(r.cantCond==0) return true;   // sin condiciones: siempre pasa
  if(r.operador=="ALGUNA"){
    for(int i=0;i<r.cantCond;i++) if(evalCondicion(r.cond[i])) return true;
    return false;
  } else {  // TODAS
    for(int i=0;i<r.cantCond;i++) if(!evalCondicion(r.cond[i])) return false;
    return true;
  }
}

// Arbitro de rol para GPIO25 (compartido por IR TX / entrada NA-NC / salida
// SALIDA25). El primer uso en ejecucion fija el rol; un segundo uso en el rol
// opuesto se ignora y se registra, para que ninguno pise el pinMode del otro.
// 0 = sin usar, 1 = entrada (disparador PIN), 2 = salida (SALIDA25).
int8_t pin25Rol = 0;

// Ejecuta la accion de una regla
void ejecutarAccion(const Regla& r){
  // Tick opcional: dejar constancia del nombre de la regla en los eventos de Alarma
  // (sin emoji de fuego; la tabla de eventos muestra el texto tal cual). ALARMA_SONAR
  // ya registra su propio evento mas abajo, asi que no lo duplicamos aqui.
  if(r.evento && r.accTipo!="ALARMA_SONAR") registrarEventoAlarma(r.nombre);
  if(r.accTipo=="IR"){
    ejecutarComandoIR(r.accParam);   // reutiliza la funcion existente (dispositivo~boton)
  } else if(r.accTipo=="ALARMA"){
    cfg.alarmaActiva = (r.accParam=="on"); guardarConfig();
  } else if(r.accTipo=="RELE"){
    if(r.accParam=="on"){ digitalWrite(RELE_PIN, RELE_ON); releTimerActivo=false; }
    else if(r.accParam=="off"){ digitalWrite(RELE_PIN, RELE_OFF); releTimerActivo=false; }
    else if(r.accParam=="toggle"){ /* leer estado actual e invertir */
      digitalWrite(RELE_PIN, digitalRead(RELE_PIN)==RELE_ON ? RELE_OFF : RELE_ON); releTimerActivo=false; }
    else if(r.accParam.startsWith("timer|")){
      // formato: timer|<on|off>|<minutos>
      int b1=r.accParam.indexOf('|'), b2=r.accParam.indexOf('|',b1+1);
      String est   = r.accParam.substring(b1+1,b2);
      long  minutos = r.accParam.substring(b2+1).toInt();
      if(minutos<1) minutos=1;
      bool encender = (est=="on");
      digitalWrite(RELE_PIN, encender ? RELE_ON : RELE_OFF);   // estado inicial
      releTimerEstadoFinal = encender ? RELE_OFF : RELE_ON;    // al vencer, el estado opuesto
      releTimerVenceMs = millis() + (uint32_t)minutos*60000UL; // se re-arma en cada disparo
      releTimerActivo = true;
      registrar("RELE: temporizador "+est+" por "+String(minutos)+" min");
    }
  } else if(r.accTipo=="SALIDA25"){
    // Salida digital auxiliar en GPIO25. Solo valida si la pestana IR esta
    // desactivada (si no, el pin lo usa el emisor IR).
    if(cfg.irTab){ registrarNivel(1,"AUTOM: SALIDA25 ignorada (pestana IR activa)"); }
    else if(pin25Rol==1){
      static bool avisado25s=false;
      if(!avisado25s){ registrarNivel(1,"AUTOM: GPIO25 ya es entrada de pin; SALIDA25 ignorada"); avisado25s=true; }
    }
    else {
      static bool s25Init=false;
      if(!s25Init){ pin25Rol=2; pinMode(25, OUTPUT); s25Init=true; }
      if(r.accParam=="on") digitalWrite(25, HIGH);
      else if(r.accParam=="off") digitalWrite(25, LOW);
      else if(r.accParam=="toggle") digitalWrite(25, digitalRead(25)==HIGH ? LOW : HIGH);
    }
  } else if(r.accTipo=="LORA"){
    // formato accParam: destino~comando~arg
    int s1=r.accParam.indexOf('~'), s2=r.accParam.indexOf('~',s1+1);
    if(s1>0){ String dest=r.accParam.substring(0,s1);
      String cmd = s2>0 ? r.accParam.substring(s1+1,s2) : r.accParam.substring(s1+1);
      String arg = s2>0 ? r.accParam.substring(s2+1) : "";
      // El otro nodo SOLO dispara reglas cuando recibe un frame "CMD" (con el
      // nombre del comando en el argumento). Por eso, un nombre personalizado
      // (ej. "Alarma1") se envia como CMD -> dispara la regla por nombre, con
      // reintento + ACK + relay por nodos. Los comandos integrados van tal cual.
      if(cmd=="ALARMA_ON" || cmd=="ALARMA_OFF"){
        encolarCmdLoRa(dest, cmd, arg);          // el otro nodo los maneja directo y confirma
      } else if(cmd=="ESTADO" || cmd=="IR"){
        enviarLoRaComando(dest, cmd, arg);        // una sola vez (no devuelven ACK)
      } else {
        encolarCmdLoRa(dest, "CMD", cmd);         // nombre de comando -> dispara regla en destino
      }
    }
  } else if(r.accTipo=="NOTIFICAR"){
    enviarNotificacion(r.accParam);
  } else if(r.accTipo=="ALARMA_SONAR"){
    if(!alarmaEnclavada){
      estadoAlarma=AL_ALARMA; alarmaEnclavada=true; alarmaInicioMs=millis();
      pruebaAlarma=true;   // marca que fue disparada (no por sensor local)
      dispararReglaAlarma("inicio");
      registrar("ALARMA: activada por regla (ALARMA_SONAR)");
      registrarEventoAlarma("Regla: "+r.nombre);
    }
  } else if(r.accTipo=="ALARMA_RESET"){
    // Silenciar / resetear la alarma (equivale al boton o al BOOT fisico)
    alarmaEnclavada=false; estadoAlarma=AL_NORMAL; pruebaAlarma=false; alarmaInicioMs=0;
    snoozeHastaMs=0; ultimaEmergenciaMs=0;
    digitalWrite(BUZZER_PIN,LOW);
    pausarHumoTrasSilencio();   // si fue por humo, inicia la pausa del sensor
    dispararReglaAlarma("fin");
    registrar("ALARMA: silenciada/reseteada por regla (ALARMA_RESET)");
  } else if(r.accTipo=="FORZAR_AP"){
    // Fuerza el modo AP en el proximo arranque y reinicia (recuperacion de acceso)
    forzarModoAPyReiniciar("regla '"+r.nombre+"'");
  } else if(r.accTipo=="WIFI"){
    // Conmuta el AP concurrente en caliente (mismo camino probado que el switch del portal).
    // No ofrecemos forzar AP puro a proposito (eso reinicia; para eso esta FORZAR_AP).
    // aplicarApSimultaneo() es no-op en AP puro, asi que nunca deja sin acceso. Cualquier
    // accParam != "apsta" cae en "sta" (default seguro).
    bool nuevo = (r.accParam=="apsta");
    if(cfg.apSimultaneo!=nuevo){   // solo si cambia: evita escrituras NVS y reaplicar de gusto
      cfg.apSimultaneo=nuevo; guardarConfig(); apStaCambioPend=true;
      registrar(String("WIFI: regla '")+r.nombre+"' -> "+(nuevo?"STA+AP":"solo WiFi (STA)"));
    }
  } else if(r.accTipo=="REINICIAR"){
    // Solo permitido si el disparador es LoRa (seguridad)
    if(r.dispTipo=="LORA"){
      registrarNivel(1, "Reinicio ordenado por LoRa (regla '"+r.nombre+"')");
      delay(1500);          // dar tiempo a cerrar SD y log
      ESP.restart();
    } else {
      registrarNivel(1, "Accion REINICIAR ignorada: solo permitida desde LoRa (regla '"+r.nombre+"')");
    }
  }
  registrar("AUTOM: regla '"+r.nombre+"' ejecutada");
}

// Lista de pines validos para señal NA/NC segun deteccion local
// Devuelve true si el pin es usable en este momento
bool pinSenalValido(uint8_t pin){
  if(pin==39) return true;                        // siempre disponible
  if(!cfg.deteccionLocal && (pin==36||pin==35||pin==4)) return true;  // solo si deteccion local OFF
  if(!cfg.irTab && (pin==34||pin==25)) return true;  // IR desactivado: pines IR libres (34 solo entrada)
  return false;
}

// Evalua los disparadores de pin (NA/NC) en las reglas
void evaluarPinesSenal(){
  for(int i=0;i<cantReglasRAM;i++){
    Regla& r = reglasRAM[i];
    if(!r.activa) continue;
    if(r.dispTipo!="PIN") continue;
    // dispParam: "pin|modo" o "pin|modo|bloqueoMin"  ej "39|NA" o "39|NC|10"
    int sep=r.dispParam.indexOf('|');
    if(sep<0) continue;
    uint8_t pin=r.dispParam.substring(0,sep).toInt();
    int sep2=r.dispParam.indexOf('|',sep+1);
    String modo = (sep2<0) ? r.dispParam.substring(sep+1) : r.dispParam.substring(sep+1,sep2);
    long bloqueoMin = (sep2<0) ? 0 : r.dispParam.substring(sep2+1).toInt();   // minutos de bloqueo tras disparo
    if(bloqueoMin<0) bloqueoMin=0;
    if(!pinSenalValido(pin)) continue;   // el pin no esta disponible ahora

    // GPIO25 ya tomado como salida (SALIDA25): no usarlo como entrada
    if(pin==25){
      if(pin25Rol==2){
        static bool avisado25=false;
        if(!avisado25){ registrarNivel(1,"AUTOM: GPIO25 ya es salida; se ignora su uso como entrada de pin"); avisado25=true; }
        continue;
      }
      pin25Rol=1;   // queda como entrada
    }

    // Configurar el pin como entrada (una vez)
    // GPIO4 tiene pull-up interno; 39/36/35 necesitan pull-up externo
    static bool pinConfig[40]={false};
    if(!pinConfig[pin]){
      if(pin==4) pinMode(pin, INPUT_PULLUP);
      else pinMode(pin, INPUT);   // input-only: pull-up externo requerido
      pinConfig[pin]=true;
    }

    bool lectura = digitalRead(pin);   // HIGH o LOW
    // NA (normalmente abierto): dispara cuando se CIERRA el circuito (pasa a LOW con pull-up)
    // NC (normalmente cerrado): dispara cuando se ABRE (pasa a HIGH)
    bool activo = (modo=="NA") ? (lectura==LOW) : (lectura==HIGH);

    // Buscar/actualizar el estado anterior de este pin
    int idx=-1;
    for(int k=0;k<cantPinesSenal;k++) if(pinesSenal[k].pin==pin){ idx=k; break; }
    if(idx<0 && cantPinesSenal<4){ idx=cantPinesSenal++; pinesSenal[idx].pin=pin; pinesSenal[idx].inicializado=false; }
    if(idx<0) continue;

    // Dispara solo en la TRANSICION a activo (no continuamente)
    if(pinesSenal[idx].inicializado){
      if(activo && !pinesSenal[idx].estadoAnterior){
        // ¿Esta regla esta en periodo de bloqueo tras un disparo previo?
        bool bloqueada = (reglaPinBloqueoHasta[i]!=0) &&
                         ((int32_t)(millis()-reglaPinBloqueoHasta[i]) < 0);
        if(bloqueada){
          // Ignorar el disparo: seguimos "leyendo" pero sin ejecutar ni spamear log
        } else if(condicionesCumplen(r)){
          ejecutarAccion(r);
          registrar("AUTOM: regla '"+r.nombre+"' por señal pin "+String(pin));
          // Si tiene intervalo de bloqueo, armarlo (anti-spam, p.ej. PIR)
          if(bloqueoMin>0){
            reglaPinBloqueoHasta[i] = millis() + (uint32_t)bloqueoMin*60000UL;
            if(reglaPinBloqueoHasta[i]==0) reglaPinBloqueoHasta[i]=1;   // evitar 0 (=sin bloqueo)
            registrar("AUTOM: regla '"+r.nombre+"' bloqueada "+String(bloqueoMin)+" min");
          }
        }
      }
    }
    // Al vencer el bloqueo, limpiamos el marcador (vuelve a lectura continua)
    if(reglaPinBloqueoHasta[i]!=0 && (int32_t)(millis()-reglaPinBloqueoHasta[i])>=0)
      reglaPinBloqueoHasta[i]=0;
    pinesSenal[idx].estadoAnterior=activo;
    pinesSenal[idx].inicializado=true;
  }
}

// Evalua todas las reglas (disparadores de tiempo por ahora)
void evaluarReglas(){
  if(cantReglasRAM==0) return;
  if(millis()-ultEvalReglas < EVAL_INTERVALO) return;
  ultEvalReglas = millis();

  // Hora actual: solo si el reloj es valido. Los disparadores por sensor
  // (TEMP/HUMO), PERIODICO y ARRANQUE no la necesitan y funcionan sin RTC.
  bool hv = horaValida();
  char horaActual[6]=""; char fechaHoraAct[20]=""; String marcaDia="";
  if(hv){
    DateTime now=obtenerHora();
    snprintf(horaActual,sizeof(horaActual),"%02d:%02d",now.hour(),now.minute());
    snprintf(fechaHoraAct,sizeof(fechaHoraAct),"%04d-%02d-%02d %02d:%02d",
      now.year(),now.month(),now.day(),now.hour(),now.minute());
    marcaDia = String(now.year())+"-"+String(now.month())+"-"+String(now.day())+" "+String(horaActual);
  }

  for(int i=0;i<cantReglasRAM;i++){
    Regla& r = reglasRAM[i];
    if(!r.activa) continue;

    bool disparar=false;
    String marca="";

    if(r.dispTipo=="HORA"){
      if(hv && r.dispParam==String(horaActual)){ disparar=true; marca=marcaDia; }
    }
    else if(r.dispTipo=="FECHA"){
      if(hv && r.dispParam==String(fechaHoraAct)){ disparar=true; marca=String(fechaHoraAct); }
    }
    else if(r.dispTipo=="TEMP"){
      // param: comparador|valor  (ej. ">|30")
      int b=r.dispParam.indexOf('|');
      String comp = r.dispParam.substring(0,b);
      float umbral = r.dispParam.substring(b+1).toFloat();
      bool ahora=false;
      if(comp==">") ahora = (ultTemp > umbral);
      else if(comp=="<") ahora = (ultTemp < umbral);
      else if(comp==">=") ahora = (ultTemp >= umbral);
      else if(comp=="<=") ahora = (ultTemp <= umbral);
      // Dispara solo en el CRUCE (de no-cumplido a cumplido)
      if(ahora && !tempCruceAnterior[i]){
        disparar=true;
        marca="cruce-"+String(millis());   // marca unica: cada cruce es un evento distinto
      }
      tempCruceAnterior[i] = ahora;   // recordamos para la proxima
    }
    else if(r.dispTipo=="HUMO"){
      // param: comparador|valor  (ej. ">|600"). Dispara en el CRUCE, como TEMP.
      int b=r.dispParam.indexOf('|');
      String comp = r.dispParam.substring(0,b);
      long umbral = r.dispParam.substring(b+1).toInt();
      bool ahora=false;
      if(comp==">") ahora = (ultHumo > umbral);
      else if(comp=="<") ahora = (ultHumo < umbral);
      else if(comp==">=") ahora = (ultHumo >= umbral);
      else if(comp=="<=") ahora = (ultHumo <= umbral);
      if(ahora && !humoCruceAnterior[i]){ disparar=true; marca="cruceH-"+String(millis()); }
      humoCruceAnterior[i] = ahora;
    }
    else if(r.dispTipo=="PERIODICO"){
      // param: minutos. Primer disparo tras ese intervalo (no al arrancar).
      long minutos = r.dispParam.toInt(); if(minutos<1) minutos=1;
      uint32_t periodo = (uint32_t)minutos*60000UL;
      if(periodicoUltMs[i]==0){ periodicoUltMs[i]=millis(); }   // init perezoso (no dispara)
      else if(millis()-periodicoUltMs[i] >= periodo){ disparar=true; marca="per-"+String(millis()); periodicoUltMs[i]=millis(); }
    }
    else if(r.dispTipo=="ARRANQUE"){
      // Una sola vez por arranque, tras la gracia (para que el WiFi/LoRa ya esten
      // listos y una notificacion de arranque no se pierda).
      if(!arranqueHecho && millis()>ARRANQUE_GRACE_MS){ disparar=true; marca="arranque"; }
    }
    // (LORA e IR se disparan por otros caminos)

    if(disparar && !yaDisparo(r.id,marca)){
      if(condicionesCumplen(r)){
        ejecutarAccion(r);
      } else {
        registrar("AUTOM: regla '"+r.nombre+"' disparada pero condiciones no cumplen");
      }
      marcarDisparo(r.id,marca);
    }
  }
  if(millis()>ARRANQUE_GRACE_MS) arranqueHecho = true;   // recien tras la gracia marcamos ARRANQUE como procesado
}

// Dispara reglas con disparador ALARMA (evento: "inicio" o "fin")
void dispararReglaAlarma(const String& evento){
  for(int i=0;i<cantReglasRAM;i++){
    Regla& r = reglasRAM[i];
    if(!r.activa) continue;
    if(r.dispTipo=="ALARMA" && r.dispParam==evento){
      if(condicionesCumplen(r)){
        ejecutarAccion(r);
        registrar("AUTOM: regla '"+r.nombre+"' ejecutada por alarma ("+evento+")");
      }
    }
  }
}

// Dispara reglas con disparador BOOT (toque corto del boton, con la alarma en reposo).
// Permite asignar al boton una funcion personalizada por regla (ej. enviar un comando LoRa).
void dispararReglaBoot(){
  for(int i=0;i<cantReglasRAM;i++){
    Regla& r = reglasRAM[i];
    if(!r.activa) continue;
    if(r.dispTipo=="BOOT"){
      if(condicionesCumplen(r)){
        ejecutarAccion(r);
        registrar("AUTOM: regla '"+r.nombre+"' ejecutada por boton BOOT");
      }
    }
  }
}

// Traduce un disparador a texto legible
String disparadorLegible(const String& tipo, const String& param){
  if(tipo=="HORA") return "A las "+param;
  if(tipo=="FECHA") return "El "+param;
  if(tipo=="TEMP"){ int b=param.indexOf('|'); return "Si temp "+param.substring(0,b)+" "+param.substring(b+1)+"C"; }
  if(tipo=="HUMO"){ int b=param.indexOf('|'); return "Si humo "+param.substring(0,b)+" "+param.substring(b+1); }
  if(tipo=="PERIODICO") return "Cada "+param+" min";
  if(tipo=="ARRANQUE") return "Al arrancar el nodo";
  if(tipo=="BOOT") return "Al tocar el boton BOOT";
  if(tipo=="LORA") return "Al recibir CMD '"+param+"'";
  if(tipo=="ALARMA") return param=="inicio" ? "Cuando hay incendio" : "Cuando se resetea la alarma";
  if(tipo=="PIN"){
    int s=param.indexOf('|'); int s2=param.indexOf('|',s+1);
    String pin=param.substring(0,s);
    String modo=(s2<0)?param.substring(s+1):param.substring(s+1,s2);
    String txt="Señal pin "+pin+" ("+modo+")";
    if(s2>=0){ long cd=param.substring(s2+1).toInt(); if(cd>0) txt+=", bloqueo "+String(cd)+" min"; }
    return txt;
  }
  return tipo+" "+param;
}
// Traduce una accion a texto legible
String accionLegible(const String& tipo, const String& param){
  if(tipo=="IR"){
    int t=param.indexOf('~');
    if(t>=0 && param.substring(t+1).startsWith("@EST@")) return "Enviar IR aire (estado manual): "+param.substring(t+6);
    return "Enviar IR: "+param;
  }
  if(tipo=="ALARMA") return "Alarma "+param;
  if(tipo=="RELE"){
    if(param.startsWith("timer|")){
      int b1=param.indexOf('|'), b2=param.indexOf('|',b1+1);
      String est=param.substring(b1+1,b2); String min=param.substring(b2+1);
      return "Rele: "+String(est=="on"?"encender":"apagar")+" por "+min+" min (temporizador)";
    }
    return "Rele "+param;
  }
  if(tipo=="SALIDA25") return "Salida GPIO25 "+param;
  if(tipo=="LORA") return "Enviar LoRa: "+param;
  if(tipo=="NOTIFICAR") return "Notificar: "+param; // ntfy
  if(tipo=="REINICIAR") return "Reiniciar el nodo";
  if(tipo=="ALARMA_SONAR") return "Hacer sonar alarma";
  if(tipo=="ALARMA_RESET") return "Silenciar / resetear alarma";
  if(tipo=="FORZAR_AP") return "Forzar modo AP y reiniciar";
  if(tipo=="WIFI") return param=="apsta" ? "WiFi: STA+AP" : "WiFi: solo WiFi (STA)";
  return tipo+" "+param;
}
// Cambia el estado activa de una regla en su archivo + recarga RAM
bool setReglaActiva(const String& id, bool activa){
  Regla r;
  if(!leerRegla(id,r)) return false;
  r.activa=activa;
  bool ok=guardarRegla(r);
  if(ok) recargarReglasPend=true;   // la recarga a RAM la hace el loop (no la tarea web)
  return ok;
}

// Formatea segundos de uptime a texto
String uptimeStr(){
  uint32_t s = millis()/1000;
  uint32_t d=s/86400; s%=86400; uint32_t h=s/3600; s%=3600; uint32_t m=s/60;
  char b[24];
  if(d>0) snprintf(b,sizeof(b),"%lud %luh %lum",d,h,m);
  else snprintf(b,sizeof(b),"%luh %lum",h,m);
  return String(b);
}

void pantHora(){
  u8g2.clearBuffer(); aplicarVarianteBurn();
  u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,10,"Fecha y Hora");
  oledHLine(13);
  if(horaValida()){
    DateTime now=obtenerHora();
    char f[16],h[16];
    snprintf(f,sizeof(f),"%02d/%02d/%04d",now.day(),now.month(),now.year());
    snprintf(h,sizeof(h),"%02d:%02d",now.hour(),now.minute());   // sin segundos
    u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,34,f);
    u8g2.setFont(u8g2_font_9x15_tr); oledDraw(0,56,h);
  } else {
    u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,38,"Sin hora");
  }
  u8g2.sendBuffer();
}
void pantRed(){
  u8g2.clearBuffer(); aplicarVarianteBurn();
  u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,10,"Red");
  oledHLine(13);
  char l[24];
  if(modoRed==MODO_STA) snprintf(l,sizeof(l),"%s", WiFi.SSID().c_str());
  else                  snprintf(l,sizeof(l),"Modo: AP");
  oledDraw(0,28,l);
  snprintf(l,sizeof(l),"IP:%s", ipTexto.c_str());
  oledDraw(0,42,l);
  if(apSimultActivo){ snprintf(l,sizeof(l),"AP:%s", WiFi.softAPIP().toString().c_str()); oledDraw(0,56,l); }  // AP+STA: mostrar la IP del AP propio
  else if(modoRed==MODO_STA){ int rssi=WiFi.RSSI(); int cal=constrain(2*(rssi+100),0,100); snprintf(l,sizeof(l),"Senal: %d%%",cal); oledDraw(0,56,l); }
  else { snprintf(l,sizeof(l),"Clientes: %d",WiFi.softAPgetStationNum()); oledDraw(0,56,l); }
  u8g2.sendBuffer();
}
void pantSensores(){
  u8g2.clearBuffer(); aplicarVarianteBurn();
  u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,10,"Sensores");
  oledHLine(13);
  char l[24];
  if(cfg.deteccionLocal){
    snprintf(l,sizeof(l),"Temp: %.1f C",ultTemp); oledDraw(0,32,l);
    if(cfg.humoFijoActivo || cfg.humoSaltoActivo) snprintf(l,sizeof(l),"Humo: %u",ultHumo);
    else snprintf(l,sizeof(l),"Humo: OFF");
    oledDraw(0,50,l);
  } else {
    oledDraw(0,32,"Deteccion local OFF");
    oledDraw(0,48,"(solo alerta remota)");
  }
  u8g2.sendBuffer();
}
void pantLoRa(){
  u8g2.clearBuffer(); aplicarVarianteBurn();
  u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,10,"LoRa");
  oledHLine(13);
  char l[24];
  // ID en fuente normal
  snprintf(l,sizeof(l),"ID: %s",cfg.miId.c_str());
  u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,28,l);
  // Msgs sin leer (mismo contador que la barra de estado del portal web:
  // se pone en 0 cuando el usuario abre la pestana de Comunicacion)
  snprintf(l,sizeof(l),"Msgs: %lu",msgNuevos);
  u8g2.setFont(u8g2_font_9x15_tr); oledDraw(0,52,l);
  u8g2.sendBuffer();
}
// Cache de info de SD para la pantalla "Sistema". Evita leer la SD en cada
// refresco del OLED (esa lectura provocaba un pico de voltaje que hacia sonar
// el buzzer). Solo se relee cuando sdOk cambia de estado (retiro/insercion en
// caliente); el resto del tiempo se muestra el valor cacheado.
int  sdPctCache    = 0;      // % ocupado cacheado
bool sdCacheValido = false;  // ya se leyo al menos una vez con SD presente
bool sdOkPrevCache = false;  // estado de sdOk en la ultima actualizacion del cache

void pantSistema(){
  u8g2.clearBuffer(); aplicarVarianteBurn();
  u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,10,"Sistema");
  oledHLine(13);
  char l[24];
  snprintf(l,sizeof(l),"Up: %s",uptimeStr().c_str()); oledDraw(0,26,l);
  // RAM: % ocupado (total ESP32 = 320KB aprox util)
  uint32_t ramTotal=ESP.getHeapSize();
  int ramPct = ramTotal>0 ? (100-(ESP.getFreeHeap()*100/ramTotal)) : 0;
  snprintf(l,sizeof(l),"RAM: %d%% ocup",ramPct); oledDraw(0,38,l);
  // ROM (flash del sketch): % ocupado
  uint32_t romTotal=ESP.getFreeSketchSpace()+ESP.getSketchSize();
  int romPct = romTotal>0 ? (ESP.getSketchSize()*100/romTotal) : 0;
  snprintf(l,sizeof(l),"ROM: %d%% ocup",romPct); oledDraw(0,50,l);
  // SD: % ocupado (cacheado; solo se relee la SD si sdOk cambio de estado)
  if(sdOk != sdOkPrevCache){   // hot-swap detectado: retiro o insercion
    sdOkPrevCache = sdOk;
    sdCacheValido = false;     // forzar relectura acorde al nuevo estado
  }
  if(sdOk){
    if(!sdCacheValido){        // leer la SD una sola vez y guardar el valor
      SdLock _sd;
      uint64_t tot=SD.totalBytes(), usa=SD.usedBytes();
      sdPctCache = tot>0 ? (int)(usa*100/tot) : 0;
      sdCacheValido = true;
    }
    snprintf(l,sizeof(l),"SD: %d%% ocup",sdPctCache); oledDraw(0,62,l);
  } else { oledDraw(0,62,"SD: no"); }
  u8g2.sendBuffer();
}

// Pantalla de alerta de incendio remoto (se intercala entre las normales).
// Pixeles INVERTIDOS y alternados en cada aparicion para llamar la atencion.
// Hasta 3 nodos muestra sus nombres; con mas de 3, un contador.
void pantIncendio(){
  static bool inv=false; inv=!inv;   // alterna normal/invertido en cada aparicion
  // Recolectar nombres de las alertas vigentes
  uint32_t now=millis(); String nombres[MAX_ALERTAS_INC]; int cnt=0;
  for(int i=0;i<cantAlertasIncendio && cnt<MAX_ALERTAS_INC;i++)
    if((int32_t)(now-alertasIncendio[i].hasta)<0) nombres[cnt++]=alertasIncendio[i].origen;

  u8g2.clearBuffer();
  if(inv){ u8g2.drawBox(0,0,128,64); u8g2.setDrawColor(0); }   // fondo blanco, letras negras
  else   { u8g2.setDrawColor(1); }                              // fondo negro, letras blancas

  u8g2.setFont(u8g2_font_9x15_tr);
  const char* t="** INCENDIO **"; int wt=u8g2.getStrWidth(t);
  u8g2.drawStr((128-wt)/2,14,t);
  u8g2.drawHLine(0,18,128);

  if(cnt<=3){
    u8g2.setFont(u8g2_font_6x12_tr);
    int y=32;
    for(int i=0;i<cnt;i++){
      String n="> "+nombres[i]; if(n.length()>20) n=n.substring(0,20);
      u8g2.drawStr(2,y,n.c_str()); y+=14;
    }
  } else {
    u8g2.setFont(u8g2_font_9x15_tr);
    char l[28]; snprintf(l,sizeof(l),"%d nodos",cnt);
    int wl=u8g2.getStrWidth(l); u8g2.drawStr((128-wl)/2,42,l);
    u8g2.setFont(u8g2_font_6x12_tr);
    const char* m="en incendio"; int wm=u8g2.getStrWidth(m);
    u8g2.drawStr((128-wm)/2,60,m);
  }
  u8g2.setDrawColor(1);   // restaurar para las demas pantallas
  u8g2.sendBuffer();
}

//La gestión de pantalla (contraste, invertir, apagado)
bool pantallaApagadaHorario = false;

// Pantalla de aviso cuando no se detecta la MicroSD
void pantSinSD(){
  u8g2.clearBuffer();
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_ncenB14_tr);
  { const char* t="Atencion"; int w=u8g2.getStrWidth(t); u8g2.drawStr((128-w)/2,30,t); }
  u8g2.setFont(u8g2_font_6x12_tr);
  { const char* t="Sin MicroSD"; int w=u8g2.getStrWidth(t); u8g2.drawStr((128-w)/2,52,t); }
  u8g2.sendBuffer();
}
// Pantalla de aviso cuando la SD insertada es de OTRO nodo
void pantSdAjena(){
  u8g2.clearBuffer();
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_ncenB14_tr);
  { const char* t="Atencion"; int w=u8g2.getStrWidth(t); u8g2.drawStr((128-w)/2,26,t); }
  u8g2.setFont(u8g2_font_6x12_tr);
  { const char* t="SD de otro nodo"; int w=u8g2.getStrWidth(t); u8g2.drawStr((128-w)/2,48,t); }
  u8g2.sendBuffer();
}
// Mensaje con cuenta atras, para el feedback del boton BOOT (2 lineas + numero grande)
void pantBootMensaje(const char* l1, const char* l2, int n){
  u8g2.clearBuffer(); u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_6x12_tr);
  { int w=u8g2.getStrWidth(l1); u8g2.drawStr((128-w)/2,12,l1); }
  { int w=u8g2.getStrWidth(l2); u8g2.drawStr((128-w)/2,26,l2); }
  u8g2.setFont(u8g2_font_ncenB14_tr);
  { String s=String(n); int w=u8g2.getStrWidth(s.c_str()); u8g2.drawStr((128-w)/2,58,s.c_str()); }
  u8g2.sendBuffer();
}
// Mientras se dibuja el feedback del boton BOOT, el loop no rota las pantallas normales.
bool bootOverlay=false;

// Pantalla del ultimo mensaje LoRa (indice 4). Se anima con su propio ritmo:
// si el texto entra, se muestra fijo; si es muy largo, hace scroll horizontal.
// Al terminar pasa a la pantalla de Sistema. Se llama en cada vuelta del loop.
void gestionarPantLoRaMsg(){
  static int offset=0;
  static uint32_t ultPaso=0, entroMs=0;
  static bool dibujadoFijo=false;
  if(pantLoRaMsgPrev!=4){ pantLoRaMsgPrev=4; offset=0; ultPaso=millis(); entroMs=millis(); dibujadoFijo=false; }  // entrada

  const int y = 40;
  u8g2.setFont(u8g2_font_6x12_tr);
  int w = u8g2.getStrWidth(ultimoLoRaMsg.c_str());

  if(w <= 126){                                   // entra entero: se dibuja UNA sola vez
    if(!dibujadoFijo){
      u8g2.clearBuffer(); aplicarVarianteBurn();
      u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,10,"Mensaje LoRa"); oledHLine(13);
      u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0, y, ultimoLoRaMsg.c_str());
      u8g2.sendBuffer();
      dibujadoFijo=true;
    }
    if(millis()-entroMs >= ROTACION_MS){ pantallaActual=5; pantLoRaMsgPrev=-1; ultRotacion=millis()-ROTACION_MS; }  // dibujar Sistema ya
  } else {                                        // muy largo: scroll horizontal, solo al avanzar
    if(millis()-ultPaso >= 40){
      ultPaso=millis();
      u8g2.clearBuffer(); aplicarVarianteBurn();
      u8g2.setFont(u8g2_font_6x12_tr); oledDraw(0,10,"Mensaje LoRa"); oledHLine(13);
      u8g2.setFont(u8g2_font_6x12_tr);
      // X negativo: u8g2 recorta. oledDraw recorta en X y no sirve para marquee;
      // aplicamos a mano solo el desplazamiento de burn-in.
      u8g2.drawStr(oledDX - offset, y + oledDY, ultimoLoRaMsg.c_str());
      u8g2.sendBuffer();
      offset += 2;
      if(offset > w + 20){ pantallaActual=5; pantLoRaMsgPrev=-1; ultRotacion=millis()-ROTACION_MS; }  // ya paso todo
    }
  }
}

// ¿Hay un mensaje LoRa recibido pendiente de mostrar en el OLED?
// Deja de estarlo al leerlo en el portal (comunicacionVista) o tras 1 hora.
bool hayMsgLoRaPendiente(){
  return ultimoLoRaMsg.length() > 0 && !comunicacionVista
         && (millis() - ultimoLoRaMsgMs < 3600000UL);
}

// Gestor central: decide que mostrar (alarma tiene prioridad; si no, rota)
void gestionarPantalla(){
  if(bootOverlay) return;   // el boton BOOT esta mostrando su cuenta atras
  if(pantallaApagadaHorario && estadoAlarma!=AL_ALARMA) return;
  // La alarma manda: si esta en incendio, no rotamos (la maneja procesarAlarma)
  if(estadoAlarma==AL_ALARMA) return;
  // La notificacion de mensajes tambien interrumpe (la maneja gestionarNotifMensajes)
  if(mostrandoNotif) return;

  // Pantalla de mensaje LoRa (indice 4): se anima aparte, por eso va ANTES del gate
  // de rotacion. Solo arranca cuando la pantalla LoRa (indice 3) ya cumplio su turno,
  // para no superponerse a ella.
  if(pantallaActual==4){
    static bool animando=false;
    if(!hayMsgLoRaPendiente()){ pantallaActual=5; ultRotacion=millis()-ROTACION_MS; pantLoRaMsgPrev=-1; animando=false; }  // nada que mostrar
    else {
      if(!animando){
        if(millis()-ultRotacion < ROTACION_MS) return;   // la pantalla LoRa sigue en su turno
        animando=true;
      }
      gestionarPantLoRaMsg();
      if(pantallaActual!=4) animando=false;   // la animacion termino
      return;
    }
  }

  if(millis()-ultRotacion < ROTACION_MS) return;
  ultRotacion = millis();

  // ¿Hay alguna alerta de incendio remota vigente? Intercalamos su pantalla
  // entre cada pantalla normal (normal, incendio, normal, incendio, ...).
  bool alerta = hayAlertaIncendio();
  if(alerta && mostrarIncendioPant){
    pantIncendio();
    mostrarIncendioPant = false;   // la proxima sera una pantalla normal
    return;                        // no avanzamos la rotacion normal
  }

  // Aviso de SD (sin tarjeta o tarjeta de otro nodo): intercalado entre pantallas normales.
  static bool mostrarSdWarn=false;
  if((!sdOk || sdAjena) && mostrarSdWarn){
    if(!sdOk) pantSinSD(); else pantSdAjena();
    mostrarSdWarn=false;
    return;
  }

  switch(pantallaActual){
    case 0: pantHora(); break;
    case 1: pantRed(); break;
    case 2: pantSensores(); break;
    case 3: pantLoRa(); break;
    // case 4 (ultimo mensaje LoRa) se maneja arriba, animado
    case 5: pantSistema(); break;
  }
  pantallaActual = (pantallaActual+1) % TOTAL_PANTALLAS;
  if(pantallaActual==4 && !hayMsgLoRaPendiente()) pantallaActual=5;   // saltar msg vacio o ya leido
  if(alerta) mostrarIncendioPant = true;   // tras cada normal, toca la de incendio
  if(!sdOk || sdAjena) mostrarSdWarn = true;   // tras cada normal, toca el aviso de SD
}

// Detecta el fin de la alarma de incendio LOCAL (cualquier via: reset manual,
// boton, timeout, desactivacion) y avisa a los otros nodos para que corten su
// notificacion al instante.
void gestionarFinIncendio(){
  static bool estabaEnAlarma=false;
  bool ahora = (estadoAlarma==AL_ALARMA);
  if(estabaEnAlarma && !ahora) enviarFinEmergenciaLoRa();
  estabaEnAlarma = ahora;
}

// Pre-aviso sonoro de la alerta de incendio remota: 3 bips cortos cada 10 s.
// La secuencia es NO bloqueante (se reproduce calculando el tramo por tiempo).
void gestionarAvisoIncendio(){
  purgarAlertasIncendio();              // limpiar alertas vencidas (contexto del loop)
  // Si la alarma esta DESACTIVADA, el buzzer de las alertas remotas tambien se
  // calla (asi el boton "Desactivar alarma" sirve en nodos con deteccion OFF).
  // La notificacion visual en el OLED sigue mostrandose (es silenciosa).
  if(!cfg.alarmaActiva){ beepIncendioInicio=0; digitalWrite(BUZZER_PIN,LOW); return; }
  if(estadoAlarma==AL_ALARMA){ beepIncendioInicio=0; return; }   // la alarma local manda el buzzer
  bool alerta = hayAlertaIncendio();
  // Cada 10 s, mientras haya alerta, disparamos la secuencia de 3 bips
  if(alerta && millis()-ultBeepIncendio > 10000){ ultBeepIncendio=millis(); beepIncendioInicio=millis(); }
  // Reproduccion de la secuencia: 3 bips de ~70ms (on/off/on/off/on/off)
  if(beepIncendioInicio!=0){
    uint32_t t=millis()-beepIncendioInicio; const uint32_t U=70;
    if(t >= 6*U){ beepIncendioInicio=0; digitalWrite(BUZZER_PIN,LOW); }
    else digitalWrite(BUZZER_PIN, (((t/U)%2)==0) ? HIGH : LOW);
  }
}

// Bloque de comandos personalizados (para reglas LoRa). Se guardan en SD, uno por linea.
const char* CMDS_PATH = "/ESP32_config/comandos.txt";

// Guarda la lista de comandos personalizados (uno por linea: nombre)
bool guardarComando(const String& nombre){
  if(!sdOk) return false;
  SdLock _sd;
  if(!SD.exists(CFG_DIR)) SD.mkdir(CFG_DIR);
  // Evitar duplicados: leer existentes
  String contenido="";
  if(SD.exists(CMDS_PATH)){
    File f=SD.open(CMDS_PATH,FILE_READ);
    if(f){ while(f.available()){ String l=f.readStringUntil('\n'); l.trim(); if(l==nombre){ f.close(); return false; } if(l.length()) contenido+=l+"\n"; } f.close(); }
  }
  contenido+=nombre+"\n";
  File w=SD.open(CMDS_PATH,FILE_WRITE); if(!w) return false;
  w.print(contenido); w.close();
  return true;
}
bool eliminarComando(const String& nombre){
  if(!sdOk) return false;
  SdLock _sd;
  if(!SD.exists(CMDS_PATH)) return false;
  String contenido=""; bool encontrado=false;
  File f=SD.open(CMDS_PATH,FILE_READ); if(!f) return false;
  while(f.available()){ String l=f.readStringUntil('\n'); l.trim();
    if(l==nombre){ encontrado=true; continue; } if(l.length()) contenido+=l+"\n"; }
  f.close();
  File w=SD.open(CMDS_PATH,FILE_WRITE); if(!w) return false;
  w.print(contenido); w.close();
  return encontrado;
}

void mostrarBienvenida(){
  if(!cfg.bienvenidaActiva) return;
  // Muestra el texto centrado por 5s; si alterna, invierte a los 2.5s
  uint32_t inicio = millis();
  while(millis()-inicio < 5000){
    bool invertir = cfg.bienvenidaAlterna && ((millis()-inicio) >= 2500);
    u8g2.clearBuffer();
    if(invertir){ u8g2.drawBox(0,0,128,64); u8g2.setDrawColor(0); }
    else u8g2.setDrawColor(1);
    // Texto centrado (fuente tipo serif para el estilo "Times")
    u8g2.setFont(u8g2_font_ncenB12_tr);   // Century Schoolbook, serif elegante
    // Partir en lineas si es largo (max ~10 chars por linea con esta fuente)
    String t = cfg.bienvenida;
    int w = u8g2.getStrWidth(t.c_str());
    if(w <= 124){
      u8g2.drawStr((128-w)/2, 38, t.c_str());
    } else {
      // Dividir en dos lineas por el espacio mas cercano al medio
      int corte = t.indexOf(' ', t.length()/2 - 4);
      if(corte<0) corte = t.length()/2;
      String l1=t.substring(0,corte), l2=t.substring(corte+1);
      int w1=u8g2.getStrWidth(l1.c_str()), w2=u8g2.getStrWidth(l2.c_str());
      u8g2.drawStr((128-w1)/2, 30, l1.c_str());
      u8g2.drawStr((128-w2)/2, 50, l2.c_str());
    }
    u8g2.setDrawColor(1);
    u8g2.sendBuffer();
    delay(100);
  }
}

void gestionarPantallaHW(){
  // La alarma SIEMPRE enciende la pantalla (prioridad de seguridad)
  if(estadoAlarma==AL_ALARMA){
    if(pantallaApagadaHorario){ u8g2.setPowerSave(0); pantallaApagadaHorario=false; }
    u8g2.setContrast(cfg.contrasteDia);   // brillo maximo en alarma
    return;
  }
  if(!horaValida()) return;
  int h = obtenerHora().hour();

  // Apagado por horario
  if(cfg.apagarHorario){
    bool enRango;
    if(cfg.apagarDesde <= cfg.apagarHasta) enRango = (h>=cfg.apagarDesde && h<cfg.apagarHasta);
    else enRango = (h>=cfg.apagarDesde || h<cfg.apagarHasta);   // cruza medianoche
    if(enRango){
      if(!pantallaApagadaHorario){ u8g2.setPowerSave(1); pantallaApagadaHorario=true; }
      return;
    } else if(pantallaApagadaHorario){ u8g2.setPowerSave(0); pantallaApagadaHorario=false; }
  }

  // Contraste segun dia/noche
  bool esDia;
  if(cfg.horaDia <= cfg.horaNoche) esDia = (h>=cfg.horaDia && h<cfg.horaNoche);
  else esDia = (h>=cfg.horaDia || h<cfg.horaNoche);
  u8g2.setContrast(esDia ? cfg.contrasteDia : cfg.contrasteNoche);

  // Invertir (por hardware)
  u8g2.sendF("c", cfg.invertirPantalla ? 0xA7 : 0xA6);
}

uint32_t ultCheckSD = 0;
// Re-verifica el estado de la SD. Re-monta si aparecio, marca ausente si se fue.
// Vuelve las credenciales del portal a los valores de fabrica (admin/ESP32SNPP)
void resetCredenciales(const char* via){
  cfg.webUser=DEF_WEB_USER; cfg.webPass=DEF_WEB_PASS; guardarConfig();
  registrarNivel(1, String("CONFIG: credenciales reseteadas a fabrica (")+via+")");
}
// Recuperacion por archivo llave: si /ResetPass.txt contiene "1", resetea las
// credenciales y borra el archivo. Se chequea al arrancar y al insertar la SD
// (NO periodicamente, para no provocar accesos SD que hacen clic el buzzer).
void verificarResetPass(){
  if(!sdOk) return;
  SdLock _sd;
  if(!SD.exists("/ResetPass.txt")) return;
  File f=SD.open("/ResetPass.txt",FILE_READ); if(!f) return;
  String c=f.readStringUntil('\n'); f.close(); c.trim();
  if(c=="1"){
    resetCredenciales("archivo /ResetPass.txt");
    SD.remove("/ResetPass.txt");   // borrar la llave tras usarla
  }
}

// Comprueba si la SD montada pertenece a ESTE nodo (marca en owner.txt).
// - Sin owner.txt: la reclama para este nodo (caso normal de SD nueva/propia).
// - owner.txt == miId: es nuestra.
// - owner.txt != miId: es de OTRO nodo -> marca sdAjena para NO cargar sus reglas
//   (se corren las fijadas en memoria interna) y avisar. Requiere cfg.miId ya cargado.
void verificarPropietarioSD(){
  sdAjena=false; sdOwnerId="";
  if(!sdOk) return;
  SdLock _sd;
  if(!SD.exists(CFG_DIR)) SD.mkdir(CFG_DIR);
  if(!SD.exists(OWNER_PATH)){
    if(cfg.miId.length()){   // SD sin dueño: la reclamamos (solo con un ID valido)
      File f=SD.open(OWNER_PATH, FILE_WRITE);
      if(f){ f.println(cfg.miId); f.close(); sdOwnerId=cfg.miId; }
    }
    return;
  }
  File f=SD.open(OWNER_PATH, FILE_READ);
  if(f){ sdOwnerId=f.readStringUntil('\n'); sdOwnerId.trim(); f.close(); }
  if(sdOwnerId.length() && cfg.miId.length() && sdOwnerId!=cfg.miId){
    sdAjena=true;
    registrarNivel(1, "SD de otro nodo ("+sdOwnerId+"): no se cargan sus reglas de automatismo");
  }
}

void verificarSD(){
  // Evitar chequear demasiado seguido (max 1 vez cada 2s) para no spamear
  if(millis()-ultCheckSD < 2000) return;
  ultCheckSD = millis();
  SdLock _sd;

  if(sdOk){
    // Estaba montada: confirmar que sigue respondiendo
    if(!SD.exists("/")){   // operacion minima de chequeo
      SD.end();            // IMPRESCINDIBLE: libera el driver. Sin esto, un SD.begin()
                           // posterior reusa el montaje viejo y no lee la tarjeta nueva.
      sdOk=false; sdAjena=false; sdOwnerId="";
      DBGLN("SD retirada");
      registrarNivel(1,"SD retirada en caliente");
    }
  }
  if(!sdOk){
    // No esta montada (o se acaba de retirar/cambiar): partir de cero y re-montar,
    // para leer SIEMPRE la tarjeta que esta presente ahora (no un montaje anterior).
    SD.end();
    if(sdBegin()){
      sdOk=true;
      DBGLN("SD detectada e incorporada");
      registrar("SD insertada e incorporada en caliente");
      // Recrear estructura si hace falta
      if(!SD.exists(DIR_BASE)) SD.mkdir(DIR_BASE);
      verificarPropietarioSD();   // ¿esta SD es de otro nodo?
      cargarReglasRAM();   // recargar reglas (respeta sdAjena)
      verificarResetPass();   // por si insertaron una SD con la llave de reset
    }
  }
}

//ntfy
bool enviarNtfy(const String& mensaje){
  if(!cfg.ntfyActivo) return false;
  if(modoRed != MODO_STA) return false;   // necesita internet
  String servidor = cfg.ntfyServidor.length()>0 ? cfg.ntfyServidor : "ntfy.sh";
  String topico = cfg.ntfyTopico;
  if(topico.length()==0) return false;

  String url = (cfg.ntfyHTTPS ? "https://" : "http://") + servidor + "/" + topico;
  HTTPClient http;
  bool ok=false;

  if(cfg.ntfyHTTPS){
    WiFiClientSecure client;
    client.setInsecure();   // sin verificar certificado (mas simple; para produccion se puede fijar el cert)
    client.setHandshakeTimeout(8);   // s: evita que un TLS colgado bloquee el loop (y dispare el watchdog)
    http.setConnectTimeout(5000); http.setTimeout(5000);
    http.begin(client, url);
    http.addHeader("Content-Type", "text/plain");
    http.addHeader("Title", "Alarma Domotica");
    http.addHeader("Priority", "urgent");
    int code = http.POST(mensaje);
    ok = (code>=200 && code<300);
    http.end();
  } else {
    http.setConnectTimeout(5000); http.setTimeout(5000);
    http.begin(url);
    http.addHeader("Content-Type", "text/plain");
    http.addHeader("Title", "Alarma Domotica");
    http.addHeader("Priority", "urgent");
    int code = http.POST(mensaje);
    ok = (code>=200 && code<300);
    http.end();
  }

  esp_task_wdt_reset();   // tras una operacion de red potencialmente lenta
  if(ok) registrar("NOTIF: ntfy enviada");
  else registrarNivel(1,"NOTIF: fallo envio ntfy");
  return ok;
}

// urlEncode (para que el texto con espacios/acentos no rompa la URL)
String urlEncode(const String& s){
  String o=""; char c;
  for(uint16_t i=0;i<s.length();i++){ c=s[i];
    if(isalnum(c)) o+=c;
    else { char buf[4]; snprintf(buf,sizeof(buf),"%%%02X",(uint8_t)c); o+=buf; }
  }
  return o;
}

// Telegram
bool enviarTelegram(const String& mensaje){
  if(!cfg.tgActivo) return false;
  if(modoRed != MODO_STA) return false;
  if(cfg.tgToken.length()==0 || cfg.tgChatId.length()==0) return false;

  // Telegram exige HTTPS
  WiFiClientSecure client;
  client.setInsecure();
  client.setHandshakeTimeout(8);   // s: cota el TLS para no bloquear el loop
  HTTPClient http;
  http.setConnectTimeout(5000); http.setTimeout(5000);
  String url = "https://api.telegram.org/bot" + cfg.tgToken + "/sendMessage";
  http.begin(client, url);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  // El mensaje va URL-encoded en el body
  String body = "chat_id=" + cfg.tgChatId + "&text=" + urlEncode(mensaje);
  int code = http.POST(body);
  bool ok = (code>=200 && code<300);
  http.end();

  esp_task_wdt_reset();   // tras una operacion de red potencialmente lenta
  if(ok) registrar("NOTIF: Telegram enviado");
  else registrarNivel(1,"NOTIF: fallo envio Telegram ("+String(code)+")");
  return ok;
}

void enviarNotificacion(const String& mensaje){
  bool algunoEnviado=false;
  if(cfg.ntfyActivo){ if(enviarNtfy(mensaje)) algunoEnviado=true; }
  if(cfg.tgActivo){ if(enviarTelegram(mensaje)) algunoEnviado=true; }
  if(!algunoEnviado) registrarNivel(1,"NOTIF: ningun servicio activo o todos fallaron");
}
// =======================================================================

// Prende o apaga el AP concurrente (modo AP+STA) segun cfg.apSimultaneo.
// Solo tiene efecto estando en STA (con red). Debe llamarse desde el loop o el setup,
// NO desde la tarea web, porque cambia el modo WiFi. El AP usa el MISMO canal que la STA
// (limitacion de radio unica del ESP32), por eso se levanta recien despues de conectar.
void aplicarApSimultaneo(){
  if(modoRed != MODO_STA) return;   // en AP puro o sin red no corresponde
  if(cfg.apSimultaneo && !apSimultActivo){
    String apNombre = nombreAP();
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(apNombre.c_str(), AP_PASS, WiFi.channel(), 0, 4);
    apSimultActivo = true;
    registrar("AP concurrente activado (AP+STA) en "+WiFi.softAPIP().toString());
  } else if(!cfg.apSimultaneo && apSimultActivo){
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    apSimultActivo = false;
    registrar("AP concurrente desactivado (solo STA)");
  }
}
// =======================================================================

void setup(){
  Serial.begin(115200); delay(200);
  sdMtx = xSemaphoreCreateRecursiveMutex();   // antes de cualquier acceso a la SD
  randomSeed(esp_random());   // semilla para el jitter anti-colision del relay
  u8g2.begin();
  rtcOk = rtc.begin();
  if(!rtcOk) DBGLN("RTC no detectado");
  // La init del emisor IR (ocupa GPIO25) se hace mas abajo, solo si la
  // pestana IR esta activa; si no, el pin queda libre para Automatismo.

  pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);
  pinMode(LLAMA_PIN, INPUT);
  pinMode(BOOT_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetPinAttenuation(MQ2_PIN, ADC_11db);
  ds.begin();
  ds.setWaitForConversion(false);   // conversion asincronica: no bloquear el loop ~750 ms
  bootTimeSensores = millis();
  pinMode(RELE_PIN, OUTPUT);
  digitalWrite(RELE_PIN, RELE_OFF);   // relé apagado al arrancar

  sdSPI.begin(SD_SCK,SD_MISO,SD_MOSI,SD_CS);
  sdOk=sdBegin();
  if(sdOk){
    if(!SD.exists(DIR_BASE)) SD.mkdir(DIR_BASE);
    DBGLN("SD lista");
  } else DBGLN("SD NO detectada");
  if(!sdOk) registrarNivel(2, "SD no detectada");

  cargarConfig();                       // primero la config (define el ID del nodo)
  debugSerial = cfg.debugSerial;        // aplicar preferencia del monitor serie
  verificarPropietarioSD();             // detectar si la SD es de otro nodo (usa cfg.miId)
  cargarReglasRAM();                    // respeta sdAjena: no corre reglas de una SD ajena
  escribirErrorCrash();                 // si el reinicio anterior fue anormal, dejar el archivo
  // Emisor IR: solo si la pestana IR esta activa. Si no, GPIO25 queda libre
  // para usarse en Automatismo (entrada NA/NC o salida).
  if(cfg.irTab) irsend.begin();
  verificarResetPass();   // llave de reset de credenciales en la SD (al arrancar)

  if(cfg.rotacion==2) u8g2.setDisplayRotation(U8G2_R2);
  else u8g2.setDisplayRotation(U8G2_R0);

  DBGF("Config: alarma_activa=%d (origen=%s)\n", cfg.alarmaActiva, origenConfig.c_str());
  mostrarBienvenida();
  
  // --- LoRa (receptor de comandos) ---
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if(LoRa.begin(LORA_BAND)){
    LoRa.setSpreadingFactor(cfg.loraSF);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    LoRa.setSyncWord(0x2A);
    loraOk = true;
    DBGLN("LoRa listo (receptor de comandos)");
    msgSeq = esp_random() & 0xFFFF;   // semilla para IDs de mensaje (evita choques tras reinicio)
  } else {
    loraOk = false;
    DBGLN("LoRa NO inicializo");
    registrarNivel(2, "LoRa no inicializo");
  }

  cargarWiFiFlash();

  String apNombre = nombreAP();
  if(forzarAP){
    WiFi.mode(WIFI_AP); WiFi.softAP(apNombre.c_str(), AP_PASS, 1, 0, 4);
    modoRed=MODO_AP; ipTexto=WiFi.softAPIP().toString();
    DBGLN("Modo AP forzado");
  } else {
    modoRed=MODO_AP;   // asumimos AP hasta que una red conecte
    // Intentar cada red, de la mas reciente a la mas vieja
    for(int i=0;i<cantRedes && modoRed==MODO_AP;i++){
      mostrar("Conectividad","Probando red...",redes[i].ssid.c_str(),NULL);
      DBGLN("Intentando: "+redes[i].ssid);
      WiFi.mode(WIFI_STA);
      if(redes[i].manual){
        IPAddress ip,gw,mask,dns;
        if(ip.fromString(redes[i].ip) && gw.fromString(redes[i].gw) && mask.fromString(redes[i].mask)){
          if(!(redes[i].dns.length() && dns.fromString(redes[i].dns))) dns=gw;   // DNS por defecto = gateway
          WiFi.config(ip,gw,mask,dns);   // IP estatica
        }
      } else {
        WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE);   // volver a DHCP por si quedo config previa
      }
      WiFi.begin(redes[i].ssid.c_str(), redes[i].pass.c_str());
      uint32_t t0=millis();
      while(WiFi.status()!=WL_CONNECTED && millis()-t0<WIFI_TIMEOUT_MS){ delay(500); DBG("."); }
      if(WiFi.status()==WL_CONNECTED){
        modoRed=MODO_STA; ipTexto=WiFi.localIP().toString();
        WiFi.setSleep(false);         // sin ahorro de energia del radio: el modem-sleep del ESP32
                                      // hace que lleguen tarde (o se pierdan) las conexiones entrantes
                                      // tras un rato de inactividad -> ERR_CONNECTION_TIMED_OUT en Chrome.
        WiFi.setAutoReconnect(true);  // que la pila WiFi reintente sola si el enlace se cae
        aplicarApSimultaneo();        // si el usuario activo AP+STA, levanta tambien el AP propio
        DBGLN("\nConectado a "+redes[i].ssid);
      }
    }
    // Si ninguna red guardada conecto (o no hay ninguna), quedamos en modo AP
    // para que el usuario configure la red desde Ajustes.
    if(modoRed==MODO_AP){
      WiFi.mode(WIFI_AP); WiFi.softAP(apNombre.c_str(), AP_PASS, 1, 0, 4);
      ipTexto=WiFi.softAPIP().toString();
      DBGLN("Sin red configurada, modo AP");
    }
  }

  server.on("/",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    // Respuesta chunked: sirve el HTML por partes desde PROGMEM, sin cargar todo en RAM.
    // El largo se calcula UNA vez por pedido (antes se recalculaba strlen_P en CADA chunk,
    // ~200 KB x decenas de chunks por carga: eso hacia lenta la carga/refresco del portal).
    size_t paginaLen = strlen_P(PAGINA);
    AsyncWebServerResponse *response = r->beginChunkedResponse("text/html",
      [paginaLen](uint8_t *buffer, size_t maxLen, size_t index) -> size_t {
        if(index >= paginaLen) return 0;
        size_t chunk = paginaLen - index;
        if(chunk > maxLen) chunk = maxLen;
        memcpy_P(buffer, PAGINA + index, chunk);
        return chunk;
      });
    r->send(response);
  });

  // --- Config / Alarma (Bloque 2a) ---
  server.on("/api/config",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{\"alarma_activa\":"+String(cfg.alarmaActiva?"true":"false")+"}";
    r->send(200,"application/json",j);
  });
  server.on("/api/toggle-alarma",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    cfg.alarmaActiva=!cfg.alarmaActiva;
    registrar(String("CONFIG: alarma ")+(cfg.alarmaActiva?"activada":"desactivada"));
    bool ok=guardarConfig();
    r->send(200,"application/json", ok?("{\"ok\":true,\"alarma_activa\":"+String(cfg.alarmaActiva?"true":"false")+"}"):"{\"ok\":false,\"msg\":\"no se pudo guardar\"}");
  });

  // --- IR (todos los endpoints) ---
  server.on("/api/devices",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    verificarSD();
    r->send(200,"application/json", sdOk?jsonDispositivos():String("[]"));
  });
  server.on("/api/device",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")){ r->send(400,"application/json","{\"error\":\"falta id\"}"); return; }
    String id=r->getParam("id")->value();
    if(!idValido(id)){ r->send(400,"application/json","{\"error\":\"id invalido\"}"); return; }
    r->send(200,"application/json", jsonDetalle(id));
  });
  server.on("/api/send",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")||!r->hasParam("btn")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    String id=r->getParam("id")->value(); String btn=r->getParam("btn")->value();
    if(!idValido(id)){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"id invalido\"}"); return; }
    String nom,tipo;
    if(!infoDispositivo(String(DIR_BASE)+"/"+id+".txt",nom,tipo)){ r->send(404,"application/json","{\"ok\":false,\"msg\":\"dispositivo no encontrado\"}"); return; }
    String resp;
    if(tipo=="AC") resp=enviarAire(id,btn);
    else if(tipo=="PROTO_HEX") resp=enviarProtoHex(id,btn);
    else resp=enviarClonado(id,btn);
    r->send(200,"application/json",resp);
  });
  server.on("/api/ir-map-crear",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("nombre")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta nombre\"}"); return; }
    String nombre=r->getParam("nombre")->value(); nombre.trim();
    if(nombre.length()==0||nombre.length()>40){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"nombre invalido\"}"); return; }
    String id=crearDispositivoConstruccion(nombre);
    r->send(200,"application/json", id.length()?("{\"ok\":true,\"id\":\""+id+"\"}"):"{\"ok\":false,\"msg\":\"no se pudo crear\"}");
  });
  server.on("/api/ir-map-capturar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(estadoIR==IR_ESCUCHANDO){ r->send(200,"application/json","{\"ok\":true,\"msg\":\"ya escuchando\"}"); return; }
    iniciarEscuchaIR(ESC_RAW); r->send(200,"application/json","{\"ok\":true,\"segundos\":10}");
  });
  server.on("/api/ir-map-resultado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{";
    if(estadoIR==IR_CAPTURADO) j+="\"estado\":\"capturado\",\"valores\":"+String(rawMejorLen>0?rawMejorLen-1:0);
    else if(estadoIR==IR_TIMEOUT_IR) j+="\"estado\":\"timeout\"";
    else if(estadoIR==IR_ESCUCHANDO) j+="\"estado\":\"escuchando\"";
    else j+="\"estado\":\"inactivo\"";
    j+="}";
    if(estadoIR==IR_CAPTURADO||estadoIR==IR_TIMEOUT_IR) estadoIR=IR_INACTIVO;
    r->send(200,"application/json",j);
  });
  server.on("/api/ir-map-probar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(rawTempDatos.length()==0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"nada para probar\"}"); return; }
    bool ok=enviarRawTexto(rawTempDatos);
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"error al enviar\"}");
  });
  server.on("/api/ir-map-guardar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")||!r->hasParam("nombre")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    String id=r->getParam("id")->value(); String nb=r->getParam("nombre")->value(); nb.trim();
    if(!idValido(id)||nb.length()==0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"datos invalidos\"}"); return; }
    if(rawTempDatos.length()==0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"no hay senal capturada\"}"); return; }
    bool ok=appendBoton(id,nb,rawTempDatos); if(ok) rawTempDatos="";
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo guardar\"}");
  });
  server.on("/api/ir-map-finalizar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta id\"}"); return; }
    String id=r->getParam("id")->value();
    if(!idValido(id)){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"id invalido\"}"); return; }
    r->send(200,"application/json", finalizarDispositivo(id)?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo finalizar\"}");
  });
  server.on("/api/devices-incompletos",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    if(!sdOk){ r->send(200,"application/json","[]"); return; }
    String j="["; bool primero=true;
    File dir=SD.open(DIR_BASE);
    if(dir){ File e=dir.openNextFile();
      while(e){ if(!e.isDirectory()){
        String slug=slugDe(String(e.name())); String full=String(DIR_BASE)+"/"+slug+".txt"; String nom,tipo;
        if(infoDispositivo(full,nom,tipo) && !esCompleto(full)){
          int nbot=0; File f=SD.open(full,FILE_READ);
          if(f){ while(f.available()){ String l=f.readStringUntil('\n'); l.trim(); if(l=="#BOTON") nbot++; } f.close(); }
          if(!primero) j+=","; primero=false;
          j+="{\"id\":\""+slug+"\",\"nombre\":\""+jsonEscape(nom)+"\",\"botones\":"+String(nbot)+"}";
        } } e=dir.openNextFile(); }
      dir.close(); }
    j+="]"; r->send(200,"application/json",j);
  });
  server.on("/api/dev-rename",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")||!r->hasParam("nombre")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    String id=r->getParam("id")->value(); String nuevo=r->getParam("nombre")->value(); nuevo.trim();
    if(!idValido(id)||nuevo.length()==0||nuevo.length()>40){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"datos invalidos\"}"); return; }
    r->send(200,"application/json", reescribirCampo(id,"nombre:",nuevo)?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo\"}");
  });
  server.on("/api/dev-columnas",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")||!r->hasParam("cols")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    String id=r->getParam("id")->value(); int cols=r->getParam("cols")->value().toInt();
    if(!idValido(id)||cols<2||cols>4){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"columnas invalidas\"}"); return; }
    r->send(200,"application/json", reescribirCampo(id,"columnas:",String(cols))?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo\"}");
  });
  server.on("/api/btn-rename",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")||!r->hasParam("viejo")||!r->hasParam("nuevo")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    String id=r->getParam("id")->value(); String viejo=r->getParam("viejo")->value(); String nuevo=r->getParam("nuevo")->value(); nuevo.trim();
    if(!idValido(id)||nuevo.length()==0||nuevo.length()>30){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"datos invalidos\"}"); return; }
    r->send(200,"application/json", renombrarBoton(id,viejo,nuevo)?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo\"}");
  });
  server.on("/api/dev-eliminar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    if(!r->hasParam("id")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta id\"}"); return; }
    String id=r->getParam("id")->value();
    if(!idValido(id)){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"id invalido\"}"); return; }
    String full=String(DIR_BASE)+"/"+id+".txt";
    r->send(200,"application/json", SD.remove(full.c_str())?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo eliminar\"}");
  });
  server.on("/api/ir-emitir-capturado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!capReconocido || capBits==0 || capTipoProto==decode_type_t::UNKNOWN){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"no hay codigo decodificado\"}"); return; }
    uint16_t rep=(capTipoProto==decode_type_t::SONY)?2:0;
    bool ok=irsend.send(capTipoProto,capValor,capBits,rep);
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"protocolo no emitible\"}");
  });
  server.on("/api/importar",HTTP_POST,[](AsyncWebServerRequest*r){},NULL,
    [](AsyncWebServerRequest*r, uint8_t *data, size_t len, size_t index, size_t total){
      AUTH(r);
      static String cuerpo; if(index==0) cuerpo="";
      for(size_t i=0;i<len;i++) cuerpo+=(char)data[i];
      if(index+len==total){ String resp=importarDispositivo(cuerpo); cuerpo=""; r->send(200,"application/json",resp); }
    });
  // Reconocimiento por protocolo
  server.on("/api/ir-mapproto-crear",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    if(!r->hasParam("nombre")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta nombre\"}"); return; }
    String nombre=r->getParam("nombre")->value(); nombre.trim();
    if(nombre.length()==0||nombre.length()>40){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"nombre invalido\"}"); return; }
    String id=idLibre(slugify(nombre));
    File f=SD.open((String(DIR_BASE)+"/"+id+".txt").c_str(),FILE_WRITE);
    if(!f){ r->send(500,"application/json","{\"ok\":false,\"msg\":\"no se pudo crear\"}"); return; }
    f.println("#IR-DEVICE v1"); f.println("nombre:"+nombre); f.println("tipo:PROTO_HEX"); f.println("columnas:2"); f.close();
    r->send(200,"application/json","{\"ok\":true,\"id\":\""+id+"\"}");
  });
  server.on("/api/ir-mapproto-capturar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(estadoIR==IR_ESCUCHANDO){ r->send(200,"application/json","{\"ok\":true,\"msg\":\"ya escuchando\"}"); return; }
    iniciarEscuchaIR(ESC_IDENTIFICAR); r->send(200,"application/json","{\"ok\":true,\"segundos\":10}");
  });
  server.on("/api/ir-mapproto-resultado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{";
    if(estadoIR==IR_CAPTURADO){ char hx[20]; snprintf(hx,sizeof(hx),"%llX",(unsigned long long)capValor);
      j+="\"estado\":\"capturado\",\"protocolo\":\""+capProtocolo+"\",\"bits\":"+String(capBits)+",\"hex\":\""+String(hx)+"\""; }
    else if(estadoIR==IR_TIMEOUT_IR) j+="\"estado\":\"timeout\"";
    else if(estadoIR==IR_ESCUCHANDO) j+="\"estado\":\"escuchando\"";
    else j+="\"estado\":\"inactivo\"";
    j+="}";
    if(estadoIR==IR_CAPTURADO||estadoIR==IR_TIMEOUT_IR) estadoIR=IR_INACTIVO;
    r->send(200,"application/json",j);
  });
  server.on("/api/ir-mapproto-probar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!capReconocido || capBits==0 || capTipoProto==decode_type_t::UNKNOWN){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"nada decodificado\"}"); return; }
    uint16_t rep=(capTipoProto==decode_type_t::SONY)?2:0;
    bool ok=irsend.send(capTipoProto,capValor,capBits,rep);
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no emitible\"}");
  });
  server.on("/api/ir-mapproto-guardar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    if(!r->hasParam("id")||!r->hasParam("nombre")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    String id=r->getParam("id")->value(); String nb=r->getParam("nombre")->value(); nb.trim();
    if(!idValido(id)||nb.length()==0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"datos invalidos\"}"); return; }
    if(!capReconocido || capBits==0 || capTipoProto==decode_type_t::UNKNOWN){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"no hay codigo decodificado\"}"); return; }
    char hx[20]; snprintf(hx,sizeof(hx),"%llX",(unsigned long long)capValor);
    String payload=capProtocolo+","+String(hx)+","+String(capBits);
    File f=SD.open((String(DIR_BASE)+"/"+id+".txt").c_str(),FILE_APPEND);
    if(!f){ r->send(500,"application/json","{\"ok\":false,\"msg\":\"no se pudo guardar\"}"); return; }
    f.println("#BOTON"); f.println("nombre:"+nb); f.println("proto:"+capProtocolo);
    f.println("hex:"+String(hx)); f.println("bits:"+String(capBits)); f.println("crc:"+String(crc16(payload),HEX));
    f.close();
    r->send(200,"application/json","{\"ok\":true}");
  });
  // Aires
  server.on("/api/ac-probar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("proto")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta proto\"}"); return; }
    decode_type_t vendor=acProtoDeTexto(r->getParam("proto")->value());
    if(vendor==decode_type_t::UNKNOWN){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"protocolo no soportado\"}"); return; }
    acCtrl.next.protocol=vendor; acCtrl.next.model=1; acCtrl.next.power=true; acCtrl.next.celsius=true; acCtrl.next.degrees=24;
    acCtrl.next.mode=stdAc::opmode_t::kCool; acCtrl.next.fanspeed=stdAc::fanspeed_t::kAuto;
    acCtrl.next.swingv=stdAc::swingv_t::kOff; acCtrl.next.swingh=stdAc::swingh_t::kOff;
    acCtrl.next.turbo=false; acCtrl.next.quiet=false; acCtrl.next.clean=false;
    acCtrl.next.light=false; acCtrl.next.econo=false; acCtrl.next.filter=false; acCtrl.next.beep=false; acCtrl.next.sleep=-1;
    bool ok=acCtrl.sendAc();
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no emitible\"}");
  });
  server.on("/api/ac-crear",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("proto")||!r->hasParam("nombre")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    String proto=r->getParam("proto")->value(); String nombre=r->getParam("nombre")->value(); nombre.trim();
    if(acProtoDeTexto(proto)==decode_type_t::UNKNOWN){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"protocolo no soportado\"}"); return; }
    if(nombre.length()==0||nombre.length()>40){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"nombre invalido\"}"); return; }
    String id=idLibre(slugify(nombre)); String pu=proto; pu.toUpperCase();
    bool ok=guardarEstadoAire(id,nombre,3,pu,"off","24","frio","auto","off","off","off","off","off");
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo crear\"}");
  });
  server.on("/api/ac-detectar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(estadoIR==IR_ESCUCHANDO){ r->send(200,"application/json","{\"ok\":true,\"msg\":\"ya escuchando\"}"); return; }
    iniciarEscuchaIR(ESC_IDENTIFICAR); r->send(200,"application/json","{\"ok\":true,\"segundos\":10}");
  });
  server.on("/api/ir-resultado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{";
    if(estadoIR==IR_CAPTURADO){ char hx[20]; snprintf(hx,sizeof(hx),"%llX",(unsigned long long)capValor);
      j+="\"estado\":\"capturado\",\"protocolo\":\""+capProtocolo+"\",\"bits\":"+String(capBits)+",\"hex\":\""+String(hx)+"\""; }
    else if(estadoIR==IR_TIMEOUT_IR) j+="\"estado\":\"timeout\"";
    else if(estadoIR==IR_ESCUCHANDO) j+="\"estado\":\"escuchando\"";
    else j+="\"estado\":\"inactivo\"";
    j+="}";
    if(estadoIR==IR_CAPTURADO||estadoIR==IR_TIMEOUT_IR) estadoIR=IR_INACTIVO;
    r->send(200,"application/json",j);
  });

  // Estado de sensores para la web
  server.on("/api/alarma-estado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    const char* est = (estadoAlarma==AL_ALARMA)?"alarma":(estadoAlarma==AL_PRE)?"prealarma":"normal";
    String j="{\"activa\":"+String(cfg.alarmaActiva?"true":"false");
    j+=",\"estado\":\""+String(est)+"\"";
    j+=",\"humo\":"+String(ultHumo);
    j+=",\"llama\":"+String(ultLlama?"true":"false");
    j+=",\"temp\":"+String(ultTemp,1);
    j+=",\"deteccion\":"+String(cfg.deteccionLocal?"true":"false");
    j+=",\"temp_desc\":"+String(tempErrorReg?"true":"false");
    j+=",\"enclavada\":"+String(alarmaEnclavada?"true":"false");
    j+=",\"snooze_min\":"+String((snoozeHastaMs && (int32_t)(millis()-snoozeHastaMs)<0) ? (uint32_t)((snoozeHastaMs-millis()+59999UL)/60000UL) : 0);
    j+=",\"humo_pre\":"+String(cfg.humoPre)+",\"humo_alarm\":"+String(cfg.humoAlarm);
    j+=",\"temp_pre\":"+String(cfg.tempPre,1)+",\"temp_alarm\":"+String(cfg.tempAlarm,1);
    j+=",\"humo_activo\":"+String((cfg.humoFijoActivo||cfg.humoSaltoActivo)?"true":"false");
    j+=",\"humo_salto\":"+String(humoSaltoActual);
    j+=",\"humo_fijo_on\":"+String(cfg.humoFijoActivo?"true":"false")+",\"humo_salto_on\":"+String(cfg.humoSaltoActivo?"true":"false");
    j+=",\"humo_salto_pre\":"+String(cfg.humoSaltoPre)+",\"humo_salto_alarm\":"+String(cfg.humoSaltoAlarm)+",\"humo_salto_seg\":"+String(cfg.humoSaltoSeg);
    j+=",\"alerta_remota\":"+String(hayAlertaIncendio()?"true":"false");
    // Lista de nodos que estan reportando incendio (vigentes)
    j+=",\"alertas\":[";
    uint32_t now=millis(); bool pr=true;
    for(int i=0;i<cantAlertasIncendio;i++){
      if((int32_t)(now-alertasIncendio[i].hasta)<0){
        if(!pr) j+=","; pr=false;
        j+="\""+jsonEscape(alertasIncendio[i].origen)+"\"";
      }
    }
    // Historial de alarmas (ultimos 5, del mas nuevo al mas viejo)
    j+="],\"hist\":[";
    bool ph=true;
    for(int i=0;i<histAlarmaN;i++){
      int idx=(histAlarmaPos-1-i+10)%5;
      if(!ph) j+=","; ph=false;
      j+="{\"ts\":\""+jsonEscape(histAlarma[idx].ts)+"\",\"razon\":\""+jsonEscape(histAlarma[idx].razon)+"\"}";
    }
    j+="]}";
    r->send(200,"application/json",j);
  });
  // Prueba de alarma (dispara manualmente)
  server.on("/api/alarma-prueba",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!cfg.alarmaActiva){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"alarma desactivada\"}"); return; }
    pruebaAlarma=true;
    r->send(200,"application/json","{\"ok\":true}");
  });
  // Recalibrar umbrales de pre-alarma / alarma de humo y temperatura
  server.on("/api/set-umbrales",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    auto P=[&](const char*k)->String{ return r->hasParam(k)?r->getParam(k)->value():String(""); };
    if(P("hp")==""||P("ha")==""||P("tp")==""||P("ta")==""||P("fijo")==""||P("salto")==""||P("sp")==""||P("sa")==""||P("ss")==""){
      r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    long hp=P("hp").toInt(), ha=P("ha").toInt();
    float tp=P("tp").toFloat(), ta=P("ta").toFloat();
    bool fijo=(P("fijo").toInt()==1), salto=(P("salto").toInt()==1);
    long sp=P("sp").toInt(), sa=P("sa").toInt(), ss=P("ss").toInt();
    if(hp<0||ha<0||hp>4095||ha>4095||hp>=ha){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"humo fijo invalido (pre < alarma)\"}"); return; }
    if(tp>=ta||ta>125||tp<-20){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"temp invalida\"}"); return; }
    if(sp<1||sa<1||sp>4095||sa>4095||sp>=sa){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"salto invalido (pre < alarma)\"}"); return; }
    if(ss<1||ss>120){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"tiempo invalido (1-120 s)\"}"); return; }
    cfg.humoPre=(uint16_t)hp; cfg.humoAlarm=(uint16_t)ha; cfg.tempPre=tp; cfg.tempAlarm=ta;
    cfg.humoFijoActivo=fijo; cfg.humoSaltoActivo=salto;
    cfg.humoSaltoPre=(uint16_t)sp; cfg.humoSaltoAlarm=(uint16_t)sa; cfg.humoSaltoSeg=(uint16_t)ss;
    guardarConfig();
    registrar("CONFIG: humo fijo "+String(fijo?"ON":"OFF")+" ("+String(cfg.humoPre)+"/"+String(cfg.humoAlarm)+"), salto "+String(salto?"ON":"OFF")+" ("+String(cfg.humoSaltoPre)+"/"+String(cfg.humoSaltoAlarm)+" en "+String(cfg.humoSaltoSeg)+"s)");
    r->send(200,"application/json","{\"ok\":true}");
  });
  // Silenciar / resetear
  server.on("/api/alarma-reset",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    alarmaEnclavada=false; estadoAlarma=AL_NORMAL; pruebaAlarma=false; alarmaInicioMs=0;
    snoozeHastaMs=0;   // limpia el silenciado: evita mostrar "Silenciado" estando ya en Vigilando
    dispararReglaAlarma("fin");
    digitalWrite(BUZZER_PIN,LOW);
    pausarHumoTrasSilencio();   // si fue por humo, inicia la pausa del sensor
    r->send(200,"application/json","{\"ok\":true}");
  });

  // Snooze: silenciar por N minutos (15 o 60)
  server.on("/api/alarma-snooze",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("min")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta min\"}"); return; }
    int min=r->getParam("min")->value().toInt();
    if(min!=0 && min!=15 && min!=30 && min!=60){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"solo 0/15/30/60\"}"); return; }
    snoozeHastaMs = min ? millis() + (uint32_t)min*60UL*1000UL : 0;   // min=0 cancela el silenciado
    registrar(min ? "ALARMA: silenciada "+String(min)+" min" : "ALARMA: silenciado cancelado");
    DBGF("Snooze por %d min\n", min);
    r->send(200,"application/json","{\"ok\":true}");
  });

  // Lista de eventos recibidos (mas nuevo primero) + marca como visto
  server.on("/api/com-eventos",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    msgNuevos=0; comunicacionVista=true;   // el usuario abrio la pestana: visto
    String j="[";
    for(int i=0;i<bufEventoCant;i++){
      int idx=(bufEventoIdx-1-i+MAX_EVENTOS*2)%MAX_EVENTOS;   // del mas nuevo al mas viejo
      if(i>0) j+=",";
      EventoLoRa& ev=bufferEventos[idx];
      j+="{\"tipo\":\""+ev.tipo+"\",\"texto\":\""+jsonEscape(ev.texto)+"\"";
      j+=",\"encab\":\""+jsonEscape(ev.encab)+"\",\"hora\":\""+ev.hora+"\"";
      j+=",\"sig\":"+String(ev.tieneSig?"true":"false");
      if(ev.tieneSig) j+=",\"rssi\":"+String(ev.rssi)+",\"snr\":"+String(ev.snr,1);
      j+=",\"est\":"+String(ev.estadoMsg)+"}";
    }
    j+="]"; r->send(200,"application/json",j);
  });
  // Borrar todo el historial de chat/eventos (en RAM)
  server.on("/api/com-borrar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    webBorrarChat=true;   // el loop limpia el buffer (no tocar desde la tarea web)
    r->send(200,"application/json","{\"ok\":true}");
  });
  // Enviar mensaje libre
  server.on("/api/com-enviar-msg",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("txt")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta texto\"}"); return; }
    String txt=r->getParam("txt")->value();
    if(txt.length()==0||txt.length()>200){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"largo invalido (1-200)\"}"); return; }
    if(txt.indexOf('#')>=0||txt.indexOf('~')>=0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"no se permiten # ni ~\"}"); return; }
    String dest = r->hasParam("dest") ? r->getParam("dest")->value() : (cfg.cantPeers>0 ? cfg.peers[0] : "");
    if(dest.length()==0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"no hay nodos conocidas\"}"); return; }
    if(!loraOk){ r->send(200,"application/json","{\"ok\":false,\"msg\":\"LoRa no disponible\"}"); return; }
    // No transmitimos aca (tarea web): encolamos y el loop envia (ver gestionarWebTx)
    webTxDest=dest; webTxCmd="MSG"; webTxArg=txt; webTxPend=true;
    r->send(200,"application/json","{\"ok\":true}");
  });
  // Enviar un comando predefinido
  server.on("/api/com-enviar-cmd",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("cmd")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta cmd\"}"); return; }
    String cmd=r->getParam("cmd")->value();
    String arg = r->hasParam("arg") ? r->getParam("arg")->value() : "";
    String dest = r->hasParam("dest") ? r->getParam("dest")->value() : (cfg.cantPeers>0 ? cfg.peers[0] : "");
    if(dest.length()==0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"no hay nodos conocidas\"}"); return; }
    if(!loraOk){ r->send(200,"application/json","{\"ok\":false,\"msg\":\"LoRa no disponible\"}"); return; }
    bool ok;
    if(cmd=="ESTADO"){ webTxDest=dest; webTxCmd="ESTADO"; webTxArg=arg; webTxPend=true; ok=true; }  // envia el loop
    else ok = encolarCmdLoRa(dest,cmd,arg);   // con reintento + ACK (ya difiere la TX al loop)
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"hay otro comando en curso, reintenta\"}");
  });

  // Listar comandos personalizados + peers (para el selector de destino)
  server.on("/api/comandos",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    String j="{\"comandos\":[";
    if(sdOk && SD.exists(CMDS_PATH)){
      File f=SD.open(CMDS_PATH,FILE_READ); bool primero=true;
      if(f){ while(f.available()){ String l=f.readStringUntil('\n'); l.trim();
        if(l.length()){ if(!primero) j+=","; primero=false; j+="\""+jsonEscape(l)+"\""; } } f.close(); }
    }
    j+="],\"peers\":[";
    for(int i=0;i<cfg.cantPeers;i++){ if(i>0) j+=","; j+="\""+jsonEscape(cfg.peers[i])+"\""; }
    j+="]}"; r->send(200,"application/json",j);
  });
  server.on("/api/comando-add",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("nombre")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    String n=r->getParam("nombre")->value(); n.trim(); n.toUpperCase();
    if(n.length()==0||n.length()>20||n.indexOf('#')>=0||n.indexOf('~')>=0||n.indexOf('|')>=0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"nombre invalido\"}"); return; }
    bool ok=guardarComando(n);
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"ya existe o error\"}");
  });
  server.on("/api/comando-del",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("nombre")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    bool ok=eliminarComando(r->getParam("nombre")->value());
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false}");
  });
  server.on("/api/comando-enviar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("nombre")||!r->hasParam("dest")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    String nombre=r->getParam("nombre")->value();
    String dest=r->getParam("dest")->value();
    bool ok=encolarCmdLoRa(dest,"CMD",nombre);   // con reintento + ACK
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"LoRa no disponible o hay otro comando en curso\"}");
  });

  server.on("/api/identidad",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{\"mi_id\":\""+jsonEscape(cfg.miId)+"\",\"version\":\""+String(FW_VERSION)+"\",\"tema\":\""+jsonEscape(cfg.tema)+"\",\"irtab\":"+String(cfg.irTab?"true":"false")+",\"peers\":[";
    for(int i=0;i<cfg.cantPeers;i++){ if(i>0) j+=","; j+="\""+jsonEscape(cfg.peers[i])+"\""; }
    j+="]}"; r->send(200,"application/json",j);
  });
  // Mostrar u ocultar la pestana de IR
  server.on("/api/set-irtab",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    cfg.irTab=!cfg.irTab; guardarConfig();
    registrar(String("CONFIG: Pestana IR ")+(cfg.irTab?"activada":"desactivada"));
    r->send(200,"application/json","{\"ok\":true,\"irtab\":"+String(cfg.irTab?"true":"false")+"}");
  });
  // Guardar el tema de color de la interfaz
  server.on("/api/set-tema",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("t")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta t\"}"); return; }
    String t=r->getParam("t")->value();
    if(t!="azul"&&t!="contraste"&&t!="verde"&&t!="ambar"&&t!="purpura"&&t!="gris"){
      r->send(400,"application/json","{\"ok\":false,\"msg\":\"tema invalido\"}"); return; }
    cfg.tema=t; guardarConfig();
    r->send(200,"application/json","{\"ok\":true,\"tema\":\""+t+"\"}");
  });
  server.on("/api/set-miid",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    String id=r->getParam("id")->value(); id.trim();
    if(id.length()==0||id.length()>20||id.indexOf('#')>=0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"id invalido\"}"); return; }
    cfg.miId=id; guardarConfig();
    r->send(200,"application/json","{\"ok\":true}");
  });
  server.on("/api/add-peer",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    String id=r->getParam("id")->value(); id.trim();
    if(id.length()==0||id.length()>20||id.indexOf('#')>=0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"id invalido\"}"); return; }
    if(cfg.cantPeers>=10){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"maximo 10\"}"); return; }
    for(int i=0;i<cfg.cantPeers;i++) if(cfg.peers[i]==id){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"ya existe\"}"); return; }
    cfg.peers[cfg.cantPeers++]=id; guardarConfig();
    r->send(200,"application/json","{\"ok\":true}");
  });
  server.on("/api/del-peer",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    String id=r->getParam("id")->value();
    int idx=-1; for(int i=0;i<cfg.cantPeers;i++) if(cfg.peers[i]==id) idx=i;
    if(idx<0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"no existe\"}"); return; }
    for(int i=idx;i<cfg.cantPeers-1;i++) cfg.peers[i]=cfg.peers[i+1];
    cfg.cantPeers--; guardarConfig();
    r->send(200,"application/json","{\"ok\":true}");
  });
    // Estado del tiempo actual
  server.on("/api/tiempo",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{\"tz\":"+String(cfg.tzOffset);
    if(horaValida()){
      DateTime now=obtenerHora();
      char f[24]; snprintf(f,sizeof(f),"%02d/%02d/%04d %02d:%02d:%02d",
        now.day(),now.month(),now.year(),now.hour(),now.minute(),now.second());
      j+=",\"fechahora\":\""+String(f)+"\"";
      j+=",\"rtc_fisico\":"+String(rtcOk?"true":"false");
    } else {
      j+=",\"fechahora\":\"sin hora (conecte a WiFi o setee manual)\"";
      j+=",\"rtc_fisico\":false";
    }
    j+=",\"online\":"+String(modoRed==MODO_STA?"true":"false");
    j+=",\"ntpauto\":"+String(cfg.ntpAuto?"true":"false")+"}";
    r->send(200,"application/json",j);
  });
  // Activar/desactivar la actualizacion automatica de hora por NTP cada 24h
  server.on("/api/set-ntp-auto",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    cfg.ntpAuto=!cfg.ntpAuto; guardarConfig();
    registrar(String("CONFIG: NTP automatico ")+(cfg.ntpAuto?"activado":"desactivado"));
    r->send(200,"application/json","{\"ok\":true,\"ntpauto\":"+String(cfg.ntpAuto?"true":"false")+"}");
  });
  // Cambiar zona horaria
  server.on("/api/set-tz",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("tz")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    int tz=r->getParam("tz")->value().toInt();
    if(tz<-12||tz>14){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"offset invalido (-12 a 14)\"}"); return; }
    cfg.tzOffset=tz; guardarConfig();
    // Si hay internet, resincronizamos con la zona nueva
    if(modoRed==MODO_STA) sincronizarNTPconfig();
    r->send(200,"application/json","{\"ok\":true}");
  });
  // Setear hora/fecha manual: espera y=anio, mo=mes, d=dia, h=hora, mi=min
  server.on("/api/set-hora",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("y")||!r->hasParam("mo")||!r->hasParam("d")||!r->hasParam("h")||!r->hasParam("mi")){
      r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    int y=r->getParam("y")->value().toInt();
    int mo=r->getParam("mo")->value().toInt();
    int d=r->getParam("d")->value().toInt();
    int h=r->getParam("h")->value().toInt();
    int mi=r->getParam("mi")->value().toInt();
    if(y<2020||y>2099||mo<1||mo>12||d<1||d>31||h<0||h>23||mi<0||mi>59){
      r->send(400,"application/json","{\"ok\":false,\"msg\":\"valores fuera de rango\"}"); return; }
    setearHora(y,mo,d,h,mi,0);
    r->send(200,"application/json","{\"ok\":true}");
  });
  // Resincronizar por NTP (boton)
  server.on("/api/sync-ntp",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(modoRed!=MODO_STA){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"sin internet (modo AP)\"}"); return; }
    bool ok=sincronizarNTPconfig();
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"NTP no respondio\"}");
  });
    // Leer el log (para mostrar en la web)
  server.on("/api/log",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    String salida="";
    if(sdOk){
      // Vista: servimos solo el FINAL del log (ultimos ~8 KB) para que cargue rapido,
      // sin quedarse sin RAM y con un acceso SD corto (tipido breve). El log logico es
      // registro_old.txt (mas viejo) + registro.txt (actual); si el actual no llena la
      // ventana (p. ej. recien rotado), completamos con la COLA del _old. Lectura por bloques.
      const uint32_t MAX_VISTA=8000;
      bool trunc=false;
      uint32_t curSz=0; bool hayCur=SD.exists(LOG_PATH);
      if(hayCur){ File f=SD.open(LOG_PATH,FILE_READ); if(f){ curSz=f.size(); f.close(); } }
      if(curSz < MAX_VISTA && SD.exists(LOG_OLD_PATH)){
        File f=SD.open(LOG_OLD_PATH,FILE_READ);
        if(f){
          uint32_t oSz=f.size(); uint32_t need=MAX_VISTA-curSz;
          if(oSz>need){ f.seek(oSz-need); f.readStringUntil('\n'); trunc=true; }
          char buf[513];
          while(f.available()){ int n=f.read((uint8_t*)buf,512); if(n<=0) break; buf[n]=0; salida+=buf; }
          f.close();
        }
      }
      if(hayCur){
        File f=SD.open(LOG_PATH,FILE_READ);
        if(f){
          uint32_t sz=f.size();
          if(sz>MAX_VISTA){ f.seek(sz-MAX_VISTA); f.readStringUntil('\n'); trunc=true; salida=""; }  // el actual ya llena la ventana
          char buf[513];
          while(f.available()){ int n=f.read((uint8_t*)buf,512); if(n<=0) break; buf[n]=0; salida+=buf; }
          f.close();
        }
      }
      if(trunc) salida = "(se muestra el final del registro; use Descargar para el archivo completo)\n" + salida;
    } else {
      // desde RAM, del mas viejo al mas nuevo
      for(int i=0;i<logRAMcant;i++){ int idx=(logRAMidx-logRAMcant+i+30*2)%30; salida+=logRAM[idx]+"\n"; }
    }
    // No leemos logPend[] (String) desde la tarea web: pedimos al loop que vuelque
    // lo pendiente a la SD y aparece en el proximo refresco (3s).
    if(sdOk && logPendCant>0) flushLogReq=true;
    if(salida.length()==0) salida="(sin registros)";
    r->send(200,"text/plain",salida);
  });
  // Estados dinamicos del diagrama de pines (el layout fijo lo dibuja el cliente)
  server.on("/api/diagrama",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    bool det=cfg.deteccionLocal;
    String j="{";
    j+="\"rele\":\""+String(digitalRead(RELE_PIN)==RELE_ON?"on":"off")+"\",";
    j+="\"llama\":\""+String(det?(digitalRead(LLAMA_PIN)==LOW?"det":"ok"):"off")+"\",";
    j+="\"humo\":\""+String(det?"on":"off")+"\",";
    j+="\"temp\":\""+String(det?"on":"off")+"\",";
    j+="\"ir\":"+String(cfg.irTab?"true":"false")+"}";
    r->send(200,"application/json",j);
  });
  // Valores EN VIVO de los pines para el diagrama. Usa los valores ya cacheados por
  // procesarAlarma (ultHumo/ultTemp) y lecturas digitales directas (rapidas, no bloquean);
  // no fuerza conversiones del DS18B20 aqui, asi que es liviano aunque se consulte cada 1 s.
  server.on("/api/diag-vivo",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    bool det=cfg.deteccionLocal;
    bool humoMuestreado = det && (cfg.humoFijoActivo || cfg.humoSaltoActivo);  // si no, ultHumo=0 no es lectura real
    String j="{";
    j+="\"det\":"+String(det?"true":"false");
    j+=",\"humo\":"+String(humoMuestreado?String(ultHumo):String("null"));
    j+=",\"temp\":"+String(det?String(ultTemp,1):String("null"));
    j+=",\"llama\":"+String(digitalRead(LLAMA_PIN)==LOW?1:0);
    j+=",\"rele\":"+String(digitalRead(RELE_PIN)==RELE_ON?1:0);
    j+=",\"g25\":"+String(digitalRead(IR_TX_PIN)?1:0);
    j+="}";
    r->send(200,"application/json",j);
  });
  // Descarga de los scripts importadores de IR (convierten .ir/.csv al texto de "Importar")
  server.on("/ir-script/py",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    AsyncWebServerResponse *resp=r->beginResponse(200,"text/x-python",SCRIPT_PY);
    resp->addHeader("Content-Disposition","attachment; filename=\"convertir_ir.py\"");
    r->send(resp);
  });
  server.on("/ir-script/bat",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    AsyncWebServerResponse *resp=r->beginResponse(200,"text/plain",SCRIPT_BAT);
    resp->addHeader("Content-Disposition","attachment; filename=\"convertir_ir.bat\"");
    r->send(resp);
  });
  server.on("/ir-script/sh",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    AsyncWebServerResponse *resp=r->beginResponse(200,"text/x-sh",SCRIPT_SH);
    resp->addHeader("Content-Disposition","attachment; filename=\"convertir_ir.sh\"");
    r->send(resp);
  });
  // Info del firmware disponible en la SD (para el boton "Comprobar firmware en SD")
  server.on("/api/fw-info",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    bool bin=false, md5=false; uint32_t sz=0;
    if(sdOk){
      if(SD.exists("/firmware.bin")){ bin=true; File f=SD.open("/firmware.bin",FILE_READ); if(f){ sz=f.size(); f.close(); } }
      md5=SD.exists("/firmware.md5");
    }
    r->send(200,"application/json","{\"sd\":"+String(sdOk?"true":"false")+",\"bin\":"+String(bin?"true":"false")+",\"size\":"+String(sz)+",\"md5\":"+String(md5?"true":"false")+"}");
  });
  // Lanzar la actualizacion: el loop hace el grabado (bloqueante) y reinicia.
  server.on("/api/fw-update",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!sdOk){ r->send(200,"application/json","{\"ok\":false,\"msg\":\"sin microSD\"}"); return; }
    bool hay, hayMd5; { SdLock _sd; hay=SD.exists("/firmware.bin"); hayMd5=SD.exists("/firmware.md5"); }
    if(!hay){ r->send(200,"application/json","{\"ok\":false,\"msg\":\"no hay /firmware.bin en la raiz de la SD\"}"); return; }
    if(!hayMd5){ r->send(200,"application/json","{\"ok\":false,\"msg\":\"falta /firmware.md5 (obligatorio): agregalo a la SD\"}"); return; }
    fwUpdatePend=true;
    r->send(200,"application/json","{\"ok\":true}");
  });
  // Subida de firmware por el portal (OTA por HTTP): actualizar desde el celular sin desmontar
  // el tablero ni usar microSD. Restricciones: solo por la red propia (AP), MD5 obligatorio,
  // un solo uploader a la vez. El grabado va directo a la particion OTA inactiva; si algo falla
  // (MD5, corte, archivo invalido) se aborta y el nodo sigue con el firmware actual.
  server.on("/api/fw-upload", HTTP_POST,
    [](AsyncWebServerRequest*r){
      // Auth + rate-limit TAMBIEN aca: un POST sin parte de archivo no ejecuta el callback de subida,
      // asi que sin esto un POST vacio caeria en el 200/reinicio sin autenticar.
      AUTH(r);
      // (el 401 por "no autorizado" es defensa; el no-auth normal ya lo cubre AUTH, arriba)
      if(fwHttpErr.length()){ registrarNivel(1,"FW: subida por portal rechazada/fallida ("+fwHttpErr+")"); r->send(fwHttpErr=="no autorizado"?401:400,"text/plain",fwHttpErr); return; }
      if(!fwUploadCompleto){ r->send(400,"text/plain","no se recibio el archivo firmware"); return; }
      if(Update.hasError()){ registrarNivel(1,String("FW: error en subida por portal: ")+Update.errorString()); r->send(400,"text/plain",String("error: ")+Update.errorString()); return; }
      registrarNivel(1,"FW: actualizacion por portal OK, reiniciando");
      fwUploadCompleto=false; r->send(200,"text/plain","OK"); fwHttpReboot=true;   // el loop reinicia tras responder
    },
    [](AsyncWebServerRequest*r, String filename, size_t index, uint8_t *data, size_t len, bool final){
      if(index==0){
        fwUploadCompleto=false; fwHttpErr="";
        // Auth manual (sin enviar respuesta desde el callback) + misma politica de bloqueo por IP que AUTH.
        uint32_t _ip=(uint32_t)r->client()->remoteIP();
        if(ipBloqueada(_ip)){ fwHttpErr="bloqueado"; return; }
        if(!r->authenticate(cfg.webUser.c_str(),cfg.webPass.c_str())){
          if(r->hasHeader("Authorization")) loginFallo(_ip, hashCred(r->header("Authorization")));
          fwHttpErr="no autorizado"; return;
        }
        loginOk(_ip);
        // (1) Solo por la red propia del nodo (AP): la peticion debe haber entrado por la interfaz del SoftAP.
        IPAddress apip=WiFi.softAPIP();
        if(!(apip[0] && r->client()->localIP()==apip)){ fwHttpErr="solo disponible por la red propia del nodo (AP)"; return; }
        // (2) MD5 obligatorio: ?md5=<32 hex>. Update rechaza la imagen en end() si la suma no coincide.
        String md5=""; if(r->hasParam("md5")) md5=r->getParam("md5")->value();
        md5.trim(); md5.toLowerCase();
        bool md5ok=(md5.length()==32);
        for(size_t i=0; md5ok && i<32; i++){ char c=md5[i]; if(!((c>='0'&&c<='9')||(c>='a'&&c<='f'))) md5ok=false; }
        if(!md5ok){ fwHttpErr="falta un MD5 valido (subi primero el firmware.md5)"; return; }
        // (3) No pisar un OTA desde microSD en curso (ambos caminos comparten el objeto Update).
        if(otaSDActiva){ fwHttpErr="hay una actualizacion por microSD en curso"; return; }
        // (4) Un solo uploader por portal a la vez: si hay una sesion activa reciente, rechazar; si quedo colgada (>10s sin chunks), limpiarla.
        if(Update.isRunning()){
          if(millis()-fwUltChunkMs < 10000){ fwHttpErr="ya hay una actualizacion en curso"; return; }
          Update.abort();
        }
        if(!Update.begin(UPDATE_SIZE_UNKNOWN)){ fwHttpErr=String("begin: ")+Update.errorString(); return; }
        Update.setMD5(md5.c_str());
        fwUltChunkMs=millis();
        registrarNivel(1,"FW: subida por portal ("+filename+")");
      }
      if(fwHttpErr.length()){ if(final && Update.isRunning()) Update.abort(); return; }  // ya fallo: descartar; abortar al cerrar para no dejar Update "en curso"
      fwUltChunkMs=millis();                                          // marca de actividad (detecta sesion colgada)
      if(len && Update.write(data,len)!=len){ fwHttpErr=String("write: ")+Update.errorString(); Update.abort(); return; }  // abortar para que un proximo intento pueda volver a begin()
      esp_task_wdt_reset();                                           // el grabado puede tardar: alimentar el watchdog
      if(final){
        if(index+len < 200000){ fwHttpErr="binario demasiado chico"; Update.abort(); }   // sanity minimo, igual que la via SD
        else if(!Update.end(true)) fwHttpErr=String("end: ")+Update.errorString();        // incluye MD5 mismatch => descarta
        else fwUploadCompleto=true;
      }
    });
  // Estado del toggle
  server.on("/api/log-estado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    r->send(200,"application/json","{\"activo\":"+String(cfg.registroActivo?"true":"false")+",\"sd\":"+String(sdOk?"true":"false")+",\"debug\":"+String(cfg.debugSerial?"true":"false")+"}");
  });
  // Activar/desactivar el monitor serie (modo debug)
  server.on("/api/debug-toggle",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    cfg.debugSerial=!cfg.debugSerial; debugSerial=cfg.debugSerial; guardarConfig();
    registrar(String("CONFIG: monitor serie ")+(cfg.debugSerial?"activado":"desactivado"));
    r->send(200,"application/json","{\"ok\":true,\"debug\":"+String(cfg.debugSerial?"true":"false")+"}");
  });
  // Comprobacion de presencia de microSD (re-chequea hot-swap, igual que Automatismo)
  server.on("/api/sd-estado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    verificarSD();
    r->send(200,"application/json","{\"sd\":"+String(sdOk?"true":"false")+",\"ajena\":"+String(sdAjena?"true":"false")+",\"owner\":\""+jsonEscape(sdOwnerId)+"\"}");
  });
  // Adoptar la SD actual para este nodo (reescribe owner.txt y recarga reglas)
  server.on("/api/sd-adoptar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!sdOk){ r->send(200,"application/json","{\"ok\":false,\"msg\":\"sin SD\"}"); return; }
    { SdLock _sd;
      if(SD.exists(OWNER_PATH)) SD.remove(OWNER_PATH);
      File f=SD.open(OWNER_PATH, FILE_WRITE);
      if(f){ f.println(cfg.miId); f.close(); }
    }
    sdAjena=false; sdOwnerId=cfg.miId;
    recargarReglasPend=true;   // el loop recarga las reglas (ya no es ajena)
    registrar("SD adoptada por este nodo");
    r->send(200,"application/json","{\"ok\":true}");
  });
  // Toggle on/off
  server.on("/api/log-toggle",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    cfg.registroActivo=!cfg.registroActivo; guardarConfig();
    registrar(String("Registro ")+(cfg.registroActivo?"activado":"desactivado"));
    r->send(200,"application/json","{\"ok\":true,\"activo\":"+String(cfg.registroActivo?"true":"false")+"}");
  });
  // Descargar el log como archivo
  server.on("/api/log-descargar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    flushLogReq=true; delay(60);   // el loop vuelca lo pendiente antes de descargar
    // Snapshot BAJO LOCK: si hay algo en SD y tamaño del _old (para encadenar _old + actual).
    bool haySD=false; uint32_t oldSz=0;
    { SdLock _sd;
      if(sdOk){
        bool hayOld=SD.exists(LOG_OLD_PATH), hayCur=SD.exists(LOG_PATH);
        haySD = hayOld || hayCur;
        if(hayOld){ File of=SD.open(LOG_OLD_PATH,FILE_READ); if(of){ oldSz=of.size(); of.close(); } }
      }
    }
    if(haySD){
      // Streaming por bloques: primero registro_old.txt (historial rotado) y luego
      // registro.txt (actual). Cada bloque bajo el lock, sin cargar todo a RAM (antes un
      // String con el log completo fallaba por memoria y la descarga salia vacia).
      // Nota: si el log ROTA justo durante la descarga, esta podria truncarse; es muy
      // improbable y se resuelve volviendo a descargar.
      AsyncWebServerResponse *resp = r->beginChunkedResponse("text/plain",
        [oldSz](uint8_t* buffer, size_t maxLen, size_t index) -> size_t {
          SdLock _sd;
          if(!sdOk) return 0;
          if(index < oldSz){                       // tramo del _old
            File f=SD.open(LOG_OLD_PATH,FILE_READ);
            if(!f) return 0;
            if(index >= f.size()){ f.close(); return 0; }
            f.seek(index);
            size_t can = oldSz - index; if(can>maxLen) can=maxLen;   // no pasar del fin del _old
            int n=f.read(buffer, can); f.close();
            return n>0 ? (size_t)n : 0;
          } else {                                  // tramo del actual
            File f=SD.open(LOG_PATH,FILE_READ);
            if(!f) return 0;
            uint32_t ci = index - oldSz;
            if(ci >= f.size()){ f.close(); return 0; }   // fin del log
            f.seek(ci);
            int n=f.read(buffer, maxLen); f.close();
            return n>0 ? (size_t)n : 0;
          }
        });
      resp->addHeader("Content-Disposition","attachment; filename=registro.txt");
      r->send(resp);
    } else {
      // Sin SD: servimos el buffer RAM (pocas lineas)
      String salida="";
      for(int i=0;i<logRAMcant;i++){ int idx=(logRAMidx-logRAMcant+i+30*2)%30; salida+=logRAM[idx]+"\n"; }
      if(salida.length()==0) salida="(sin registros)";
      AsyncWebServerResponse *resp = r->beginResponse(200,"text/plain",salida);
      resp->addHeader("Content-Disposition","attachment; filename=registro.txt");
      r->send(resp);
    }
  });
  server.on("/api/deteccion-local",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    r->send(200,"application/json","{\"activa\":"+String(cfg.deteccionLocal?"true":"false")+",\"irtab\":"+String(cfg.irTab?"true":"false")+"}");
  });
  server.on("/api/toggle-deteccion",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    cfg.deteccionLocal=!cfg.deteccionLocal; guardarConfig();
    registrar(String("CONFIG: deteccion local ")+(cfg.deteccionLocal?"activada":"desactivada"));
    r->send(200,"application/json","{\"ok\":true,\"activa\":"+String(cfg.deteccionLocal?"true":"false")+"}");
  });
    // Escanear redes (asincrono para no bloquear)
  server.on("/api/wifi-scan",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    int n = WiFi.scanComplete();
    if(n==-2){ WiFi.scanNetworks(true); r->send(200,"application/json","{\"estado\":\"escaneando\"}"); return; }
    if(n==-1){ r->send(200,"application/json","{\"estado\":\"escaneando\"}"); return; }
    String j="{\"estado\":\"listo\",\"redes\":[";
    for(int i=0;i<n;i++){
      if(i>0) j+=",";
      int rssi=WiFi.RSSI(i);
      int calidad = constrain(2*(rssi+100), 0, 100);   // dBm a % aproximado
      j+="{\"ssid\":\""+jsonEscape(WiFi.SSID(i))+"\",\"rssi\":"+String(rssi)+",\"calidad\":"+String(calidad)+
         ",\"abierta\":"+String(WiFi.encryptionType(i)==WIFI_AUTH_OPEN?"true":"false")+"}";
    }
    j+="]}";
    WiFi.scanDelete();
    r->send(200,"application/json",j);
  });
  // Estado WiFi actual
  server.on("/api/wifi-estado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{\"modo\":\""+String(modoRed==MODO_STA?"STA":"AP")+"\"";
    j+=",\"ssid\":\""+jsonEscape(WiFi.SSID())+"\"";
    j+=",\"ip\":\""+ipTexto+"\"";
    j+=",\"forzar_ap\":"+String(forzarAP?"true":"false");
    j+=",\"ap_nombre\":\""+jsonEscape(nombreAP())+"\"";
    j+=",\"ap_simultaneo\":"+String(cfg.apSimultaneo?"true":"false");
    j+=",\"ap_activo\":"+String(apSimultActivo?"true":"false");
    if(apSimultActivo) j+=",\"ap_ip\":\""+WiFi.softAPIP().toString()+"\"";
    if(modoRed==MODO_AP) j+=",\"clientes\":"+String(WiFi.softAPgetStationNum());
    if(modoRed==MODO_STA){ int rssi=WiFi.RSSI(); j+=",\"rssi\":"+String(rssi)+",\"calidad\":"+String(constrain(2*(rssi+100),0,100)); }
    j+="}"; r->send(200,"application/json",j);
  });
  // Listar redes guardadas
  server.on("/api/wifi-redes",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="[";
    for(int i=0;i<cantRedes;i++){ if(i>0) j+=","; j+="\""+jsonEscape(redes[i].ssid)+"\""; }
    j+="]"; r->send(200,"application/json",j);
  });
  // Agregar red (queda como prioritaria) y reiniciar
  server.on("/api/wifi-guardar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("ssid")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta ssid\"}"); return; }
    String ssid=r->getParam("ssid")->value();
    String pass=r->hasParam("pass")?r->getParam("pass")->value():"";
    agregarRed(ssid,pass);
    registrar("CONFIG: red WiFi agregada: "+ssid);
    r->send(200,"application/json","{\"ok\":true,\"msg\":\"guardada, reiniciando\"}");
    flushLogReq=true; delay(1000); ESP.restart();
  });
  // Eliminar una red de la lista
  server.on("/api/wifi-eliminar-red",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("ssid")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    String ssid=r->getParam("ssid")->value();
    for(int i=0;i<cantRedes;i++){
      if(redes[i].ssid==ssid){
        for(int k=i;k<cantRedes-1;k++) redes[k]=redes[k+1];
        cantRedes--; guardarWiFiFlash();
        r->send(200,"application/json","{\"ok\":true}"); return;
      }
    }
    r->send(404,"application/json","{\"ok\":false,\"msg\":\"no encontrada\"}");
  });
  // Toggle forzar AP
  server.on("/api/wifi-forzar-ap",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    forzarAP=!forzarAP; guardarWiFiFlash();
    r->send(200,"application/json","{\"ok\":true,\"reiniciar\":true}");
    flushLogReq=true; delay(1000); ESP.restart();
  });
  // Toggle AP + STA simultaneo (opt-in). Se aplica EN VIVO desde el loop (sin reiniciar);
  // solo tiene efecto estando conectado a una red (STA). No toca el modo solo-STA por defecto.
  server.on("/api/wifi-apsta",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    cfg.apSimultaneo=!cfg.apSimultaneo; guardarConfig();
    apStaCambioPend=true;   // el loop prende/apaga el AP (no se cambia el modo WiFi desde la tarea web)
    registrar(String("CONFIG: AP+STA ")+(cfg.apSimultaneo?"activado":"desactivado"));
    bool enSta=(modoRed==MODO_STA);
    r->send(200,"application/json","{\"ok\":true,\"apsta\":"+String(cfg.apSimultaneo?"true":"false")+",\"en_sta\":"+String(enSta?"true":"false")+"}");
  });
  // Config (auto/manual) de una red guardada
  server.on("/api/wifi-config",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("ssid")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    String ssid=r->getParam("ssid")->value();
    for(int i=0;i<cantRedes;i++){
      if(redes[i].ssid==ssid){
        bool conectada = (modoRed==MODO_STA && WiFi.SSID()==ssid);
        String j="{\"ok\":true,\"ssid\":\""+jsonEscape(ssid)+"\"";
        j+=",\"manual\":"+String(redes[i].manual?"true":"false");
        j+=",\"ip\":\""+jsonEscape(redes[i].ip)+"\",\"gw\":\""+jsonEscape(redes[i].gw)+"\"";
        j+=",\"mask\":\""+jsonEscape(redes[i].mask)+"\",\"dns\":\""+jsonEscape(redes[i].dns)+"\"";
        j+=",\"conectada\":"+String(conectada?"true":"false");
        if(conectada){ j+=",\"ip_actual\":\""+ipTexto+"\",\"rssi\":"+String(WiFi.RSSI()); }
        j+="}";
        r->send(200,"application/json",j); return;
      }
    }
    r->send(404,"application/json","{\"ok\":false,\"msg\":\"no encontrada\"}");
  });
  // Guardar config de una red y reiniciar para aplicarla
  server.on("/api/wifi-config-guardar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("ssid")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta ssid\"}"); return; }
    String ssid=r->getParam("ssid")->value();
    bool manual = r->hasParam("manual") && r->getParam("manual")->value()=="1";
    String ip=r->hasParam("ip")?r->getParam("ip")->value():"";
    String gw=r->hasParam("gw")?r->getParam("gw")->value():"";
    String mask=r->hasParam("mask")?r->getParam("mask")->value():"";
    String dns=r->hasParam("dns")?r->getParam("dns")->value():"";
    if(manual){
      IPAddress t;
      if(!t.fromString(ip) || !t.fromString(gw) || !t.fromString(mask)){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"IP/gateway/mascara invalidos\"}"); return; }
      if(dns.length() && !t.fromString(dns)){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"DNS invalido\"}"); return; }
    }
    for(int i=0;i<cantRedes;i++){
      if(redes[i].ssid==ssid){
        redes[i].manual=manual;
        redes[i].ip=manual?ip:""; redes[i].gw=manual?gw:""; redes[i].mask=manual?mask:""; redes[i].dns=manual?dns:"";
        guardarWiFiFlash();
        registrar(String("CONFIG: red '")+ssid+(manual?"' -> IP estatica":"' -> DHCP"));
        r->send(200,"application/json","{\"ok\":true}");
        flushLogReq=true; delay(1000); ESP.restart();
        return;
      }
    }
    r->send(404,"application/json","{\"ok\":false,\"msg\":\"no encontrada\"}");
  });
  server.on("/api/reglas-test",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    if(!sdOk){ r->send(200,"application/json","{\"error\":\"sin SD\"}"); return; }
    String j="["; bool primero=true;
    File dir=SD.open(REGLAS_DIR);
    if(dir){ File e=dir.openNextFile();
      while(e){ if(!e.isDirectory()){
        String slug=slugDe(String(e.name()));
        Regla rg;
        if(leerRegla(slug,rg)){
          if(!primero) j+=","; primero=false;
          j+="{\"id\":\""+slug+"\",\"nombre\":\""+jsonEscape(rg.nombre)+"\",\"activa\":"+String(rg.activa?"true":"false")+
             ",\"disp\":\""+rg.dispTipo+" "+rg.dispParam+"\",\"cond\":"+String(rg.cantCond)+",\"accion\":\""+rg.accTipo+"\"}";
        }
      } e=dir.openNextFile(); }
      dir.close();
    }
    j+="]"; r->send(200,"application/json",j);
  });
    // Listar reglas (para la pestana Automatismo)
  server.on("/api/reglas",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    verificarSD();
    if(!sdOk){
      // Sin SD: listamos las reglas fijas guardadas en memoria interna (NVS).
      Regla arr[3]; int nf=leerFijasNVS(arr);
      String j="["; for(int i=0;i<nf;i++){ Regla& rg=arr[i]; if(i) j+=",";
        j+="{\"id\":\""+jsonEscape(rg.id)+"\",\"nombre\":\""+jsonEscape(rg.nombre)+"\",\"activa\":"+String(rg.activa?"true":"false");
        j+=",\"disp\":\""+jsonEscape(disparadorLegible(rg.dispTipo,rg.dispParam))+"\"";
        j+=",\"accion\":\""+jsonEscape(accionLegible(rg.accTipo,rg.accParam))+"\"";
        j+=",\"cond\":"+String(rg.cantCond)+",\"op\":\""+rg.operador+"\",\"seq\":"+String(rg.creada)+"}";
      }
      j+="]"; r->send(200,"application/json",j); return;
    }
    if(sdAjena){ r->send(200,"application/json","{\"error\":\"SD ajena: solo corren las reglas fijas (NVS). Las reglas de esta tarjeta no se cargan ni se gestionan. Si es tuya, adoptala en Ajustes.\"}"); return; }
    String j="["; bool primero=true;
    File dir=SD.open(REGLAS_DIR);
    if(dir){ File e=dir.openNextFile();
      while(e){ if(!e.isDirectory()){
        String slug=slugDe(String(e.name()));
        Regla rg;
        if(leerRegla(slug,rg)){
          if(!primero) j+=","; primero=false;
          j+="{\"id\":\""+slug+"\",\"nombre\":\""+jsonEscape(rg.nombre)+"\",\"activa\":"+String(rg.activa?"true":"false");
          j+=",\"disp\":\""+jsonEscape(disparadorLegible(rg.dispTipo,rg.dispParam))+"\"";
          j+=",\"accion\":\""+jsonEscape(accionLegible(rg.accTipo,rg.accParam))+"\"";
          j+=",\"cond\":"+String(rg.cantCond)+",\"op\":\""+rg.operador+"\",\"seq\":"+String(rg.creada)+"}";
        }
      } e=dir.openNextFile(); }
      dir.close();
    }
    j+="]"; r->send(200,"application/json",j);
  });
  // Activar/desactivar una regla
  server.on("/api/regla-toggle",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(sdAjena){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"SD ajena: automatizacion bloqueada\"}"); return; }
    if(!r->hasParam("id")||!r->hasParam("activa")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    String id=r->getParam("id")->value();
    if(!idValido(id)){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"id invalido\"}"); return; }
    bool activa=(r->getParam("activa")->value()=="1");
    bool ok = sdOk ? setReglaActiva(id,activa) : toggleReglaFijaNVS(id,activa);
    if(ok){ recargarReglasPend=true; registrar("AUTOM: regla "+id+(activa?" activada":" desactivada")); }
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo\"}");
  });
  // Eliminar una regla
  server.on("/api/regla-eliminar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    if(sdAjena){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"SD ajena: automatizacion bloqueada\"}"); return; }
    if(!r->hasParam("id")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    String id=r->getParam("id")->value();
    if(!idValido(id)){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"id invalido\"}"); return; }
    bool ok = sdOk ? SD.remove((String(REGLAS_DIR)+"/"+id+".txt").c_str()) : eliminarReglaFijaNVS(id);
    if(ok){ recargarReglasPend=true; registrar("AUTOM: regla "+id+" eliminada"); }
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo eliminar\"}");
  });
  // Prueba directa del rele (GPIO12) sin pasar por una regla. Aisla firmware de cableado.
  server.on("/api/rele-test",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("v")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta v\"}"); return; }
    String v=r->getParam("v")->value();
    if(v=="on")          digitalWrite(RELE_PIN, RELE_ON);
    else if(v=="off")    digitalWrite(RELE_PIN, RELE_OFF);
    else if(v=="toggle") digitalWrite(RELE_PIN, digitalRead(RELE_PIN)==RELE_ON ? RELE_OFF : RELE_ON);
    else { r->send(400,"application/json","{\"ok\":false,\"msg\":\"valor invalido\"}"); return; }
    releTimerActivo=false;   // una prueba/control manual cancela cualquier temporizador pendiente
    registrar(String("RELE: prueba manual -> ")+v);
    r->send(200,"application/json","{\"ok\":true,\"v\":\""+v+"\"}");
  });
      server.on("/api/regla-crear",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(sdAjena){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"SD ajena: automatizacion bloqueada. Si la tarjeta es tuya, adoptala en Ajustes.\"}"); return; }
    if(!r->hasParam("nombre")||!r->hasParam("dtipo")||!r->hasParam("dparam")||!r->hasParam("atipo")||!r->hasParam("aparam")){
      r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan parametros\"}"); return; }
    Regla rg;
    rg.nombre = r->getParam("nombre")->value(); rg.nombre.trim();
    rg.dispTipo = r->getParam("dtipo")->value();
    rg.dispParam = r->getParam("dparam")->value();
    rg.accTipo = r->getParam("atipo")->value();
    rg.accParam = r->getParam("aparam")->value();
    rg.operador = r->hasParam("op") ? r->getParam("op")->value() : "TODAS";
    rg.activa = true;
    rg.cantCond = 0;
    // Parsear condiciones: cond0, cond1... formato "tipo|p1|p2|negada"
    for(int i=0;i<5;i++){
      String key="cond"+String(i);
      if(!r->hasParam(key)) break;
      String c=r->getParam(key)->value();
      String parts[4]; int n=0,ini=0;
      for(int k=0;k<=(int)c.length()&&n<4;k++){ if(k==(int)c.length()||c[k]=='|'){ parts[n++]=c.substring(ini,k); ini=k+1; } }
      rg.cond[rg.cantCond].tipo=parts[0];
      rg.cond[rg.cantCond].p1=n>1?parts[1]:"";
      rg.cond[rg.cantCond].p2=n>2?parts[2]:"";
      rg.cond[rg.cantCond].p3="";
      rg.cond[rg.cantCond].negada=(n>3 && parts[3]=="1");
      rg.cantCond++;
    }
    if(rg.nombre.length()==0||rg.nombre.length()>40){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"nombre invalido\"}"); return; }
    rg.sinSD = r->hasParam("sinsd") && r->getParam("sinsd")->value()=="1";
    rg.evento = r->hasParam("evento") && r->getParam("evento")->value()=="1";
    String editid = r->hasParam("editid") ? r->getParam("editid")->value() : "";
    // Sin microSD: solo se puede guardar si la regla esta marcada "Disponible sin SD",
    // y se persiste directamente en memoria interna (NVS), hasta 3.
    if(!sdOk){
      if(!rg.sinSD){ r->send(200,"application/json","{\"ok\":false,\"code\":\"NEEDSINSD\"}"); return; }
      int res=guardarReglaFijaNVS(rg, editid);
      if(res==1){ r->send(200,"application/json","{\"ok\":false,\"code\":\"MAXSINSD\"}"); return; }
      recargarReglasPend=true;
      registrar("AUTOM: regla '"+rg.nombre+"' guardada en memoria interna (sin SD)");
      r->send(200,"application/json","{\"ok\":true}"); return;
    }
    // Tope de 3 reglas en memoria interna. Se valida ANTES de borrar la vieja (en
    // edicion) para no perderla si se rechaza. Excluye la regla que se esta editando.
    if(rg.sinSD && contarReglasSinSD(editid) >= 3){
      r->send(200,"application/json","{\"ok\":false,\"code\":\"MAXSINSD\"}"); return;
    }
    // Numero de creacion (para ordenar por mas nuevo/mas viejo, sin depender del RTC):
    // en edicion se conserva el de la regla original; una regla nueva recibe el siguiente.
    if(editid.length() && idValido(editid)){ Regla vieja; if(leerRegla(editid,vieja)) rg.creada=vieja.creada; }
    if(rg.creada==0) rg.creada=++reglaCreadaMax;
    // Guardamos la NUEVA primero; solo si sale bien borramos la vieja (en edicion).
    // Asi, si la escritura falla, no se pierde la regla original.
    rg.id = idLibreRegla(slugify(rg.nombre));
    bool ok=guardarRegla(rg);
    if(ok){
      if(editid.length() && idValido(editid) && editid!=rg.id){ SdLock _sd; SD.remove((String(REGLAS_DIR)+"/"+editid+".txt").c_str()); }
      recargarReglasPend=true;
      registrar("AUTOM: regla '"+rg.nombre+"' guardada ("+String(rg.cantCond)+" cond"+(rg.sinSD?", sin SD":"")+")");
    }
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo guardar\"}");
  });
    server.on("/api/regla-detalle",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("id")){ r->send(400,"application/json","{\"error\":\"falta id\"}"); return; }
    String id=r->getParam("id")->value();
    if(!idValido(id)){ r->send(400,"application/json","{\"error\":\"id invalido\"}"); return; }
    Regla rg; bool hay;
    if(sdOk){ hay=leerRegla(id,rg); }
    else { Regla arr[3]; int nf=leerFijasNVS(arr); hay=false; for(int i=0;i<nf;i++) if(arr[i].id==id){ rg=arr[i]; hay=true; break; } }
    if(!hay){ r->send(404,"application/json","{\"error\":\"no encontrada\"}"); return; }
    String j="{\"nombre\":\""+jsonEscape(rg.nombre)+"\"";
    j+=",\"dtipo\":\""+rg.dispTipo+"\",\"dparam\":\""+jsonEscape(rg.dispParam)+"\"";
    j+=",\"atipo\":\""+rg.accTipo+"\",\"aparam\":\""+jsonEscape(rg.accParam)+"\"";
    j+=",\"sinsd\":"+String(rg.sinSD?"true":"false");
    j+=",\"evento\":"+String(rg.evento?"true":"false");
    j+=",\"op\":\""+rg.operador+"\",\"cond\":[";
    for(int i=0;i<rg.cantCond;i++){
      if(i>0) j+=",";
      j+="{\"tipo\":\""+rg.cond[i].tipo+"\",\"p1\":\""+jsonEscape(rg.cond[i].p1)+"\",\"p2\":\""+jsonEscape(rg.cond[i].p2)+"\",\"negada\":"+String(rg.cond[i].negada?"true":"false")+"}";
    }
    j+="]}"; r->send(200,"application/json",j);
  });
    server.on("/api/barra-estado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{";
    j+="\"id\":\""+jsonEscape(cfg.miId)+"\"";
    // Fecha corta
    if(horaValida()){ DateTime now=obtenerHora(); char f[12];
      snprintf(f,sizeof(f),"%02d/%02d",now.day(),now.month()); j+=",\"fecha\":\""+String(f)+"\""; }
    else j+=",\"fecha\":\"--/--\"";
    j+=",\"msgs\":"+String(msgNuevos);
    // WiFi
    if(modoRed==MODO_STA){ int rssi=WiFi.RSSI(); int cal=constrain(2*(rssi+100),0,100); j+=",\"wifi\":\""+String(cal)+"%\""; }
    else j+=",\"wifi\":\"AP\"";
    j+=",\"sd\":"+String(sdOk?"true":"false"); // NoSD
    j+=",\"sd_ajena\":"+String(sdAjena?"true":"false");
    // Alarma: estado para el color
    String alarmaEst;
    if(!cfg.alarmaActiva) alarmaEst="off";           // apagada -> amarillo
    else if(!cfg.deteccionLocal) alarmaEst="nolocal"; // deteccion local off -> gris
    else if(estadoAlarma==AL_ALARMA) alarmaEst="alarma"; // rojo
    else alarmaEst="vigilando";                       // verde
    j+=",\"alarma\":\""+alarmaEst+"\"";
    j+=",\"apsta\":"+String(apSimultActivo?"true":"false");   // chip AP+STA solo si el modo esta activo
    j+="}"; r->send(200,"application/json",j);
  });
  server.on("/api/lora-config",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    // No enviamos el token al navegador (secreto de solo escritura); solo si esta puesto.
    r->send(200,"application/json","{\"sf\":"+String(cfg.loraSF)+",\"token_set\":"+String(cfg.loraToken.length()?"true":"false")+",\"ttl\":"+String(cfg.relayTtl)+"}");
  });
  // Revelado temporal de secretos: SOLO se sirve al abrir Ajustes (bajo AUTH). El navegador
  // los muestra unos segundos y luego borra el dato del DOM; no se guardan en el frontend.
  server.on("/api/secretos",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    r->send(200,"application/json","{\"lora\":\""+jsonEscape(cfg.loraToken)+"\",\"tg\":\""+jsonEscape(cfg.tgToken)+"\"}");
  });
  // Uso del sistema (solo se calcula al pedirlo, al abrir la pestana Estado)
  server.on("/api/sistema-uso",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    uint32_t hT=ESP.getHeapSize(), hF=ESP.getFreeHeap();
    int ramPct = hT ? (int)((uint64_t)(hT-hF)*100/hT) : 0;
    uint32_t skU=ESP.getSketchSize(), skT=skU+ESP.getFreeSketchSpace();
    int romPct = skT ? (int)((uint64_t)skU*100/skT) : 0;
    String sd="--";
    if(sdOk){ SdLock _sd; uint64_t st=SD.totalBytes(); if(st){ sd=String((int)(SD.usedBytes()*100/st))+"%"; } }
    String j="{";
    j+="\"ram\":"+String(ramPct);
    j+=",\"rom\":"+String(romPct);
    j+=",\"sd\":\""+sd+"\"";
    j+=",\"uptime\":\""+uptimeStr()+"\"";
    j+="}";
    r->send(200,"application/json",j);
  });
  server.on("/api/set-relay-ttl",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("ttl")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    int v=r->getParam("ttl")->value().toInt();
    if(v<1||v>6){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"TTL valido: 1 a 6\"}"); return; }
    cfg.relayTtl=(uint8_t)v; guardarConfig();
    registrar("CONFIG: saltos de relay (TTL) cambiado a "+String(v));
    r->send(200,"application/json","{\"ok\":true,\"ttl\":"+String(v)+"}");
  });
  // Credenciales del portal: devolver el usuario actual (la clave nunca se expone)
  server.on("/api/credenciales",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    r->send(200,"application/json","{\"user\":\""+jsonEscape(cfg.webUser)+"\"}");
  });
  // Cambiar usuario y clave del portal. Tras guardar, el navegador vuelve a pedir login.
  server.on("/api/set-credenciales",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("user")||!r->hasParam("pass")){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"faltan datos\"}"); return; }
    String u=r->getParam("user")->value(); u.trim();
    String p=r->getParam("pass")->value();
    // Sin ':' (rompe Basic Auth) ni saltos de linea (rompen el archivo de config)
    if(u.length()<1||u.length()>32||p.length()<1||p.length()>32){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"usuario y clave: 1 a 32 caracteres\"}"); return; }
    if(u.indexOf(':')>=0||u.indexOf('\n')>=0||u.indexOf('\r')>=0||p.indexOf('\n')>=0||p.indexOf('\r')>=0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"caracteres no permitidos (: o salto de linea)\"}"); return; }
    cfg.webUser=u; cfg.webPass=p; guardarConfig();
    registrarNivel(1,"CONFIG: credenciales del portal cambiadas");
    r->send(200,"application/json","{\"ok\":true}");
  });
  server.on("/api/set-lora-sf",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("sf")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    int sf=r->getParam("sf")->value().toInt();
    if(sf<6||sf>12){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"SF valido: 6 a 12\"}"); return; }
    cfg.loraSF=sf; guardarConfig();
    registrar("CONFIG: LoRa SF cambiado a "+String(sf));
    r->send(200,"application/json","{\"ok\":true,\"reiniciar\":true}");
  });
  server.on("/api/set-lora-token",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!r->hasParam("token")){ r->send(400,"application/json","{\"ok\":false}"); return; }
    String t=r->getParam("token")->value(); t.trim();
    if(t.length()==0||t.length()>16||t.indexOf('#')>=0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"token invalido\"}"); return; }
    cfg.loraToken=t; guardarConfig();
    registrar("CONFIG: LoRa token cambiado");
    r->send(200,"application/json","{\"ok\":true,\"reiniciar\":true}");
  });
  // Explorador de SD: sirve el shell estatico; el navegador ordena/formatea y navega (el nodo pagina en /api/sd-list).
  server.on("/sd-explorer",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    // Sirve el shell estatico desde PROGMEM por chunks (no se copia a RAM). Ordenar/formatear y la
    // navegacion entre paginas las hace el navegador; el nodo corta cada pagina en /api/sd-list.
    size_t len=strlen_P(SD_SHELL);
    r->send(r->beginChunkedResponse("text/html",[len](uint8_t *buf,size_t maxLen,size_t index)->size_t{
      if(index>=len) return 0;
      size_t chunk=len-index; if(chunk>maxLen) chunk=maxLen;
      memcpy_P(buf,SD_SHELL+index,chunk);
      return chunk;
    }));
  });
  // Listado de una carpeta en JSON, PAGINADO en el nodo: lee solo una pagina (PAGE entradas desde
  // 'start', en orden de directorio) por pedido. Asi el nodo nunca recorre de una toda una carpeta
  // enorme (eso trababa/reiniciaba el nodo). El navegador ordena la pagina, formatea y navega con prev/next.
  server.on("/api/sd-list",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String path = r->hasParam("path") ? r->getParam("path")->value() : "/";
    if(!path.startsWith("/")) path="/"+path;
    if(path.length()>1 && path.endsWith("/")) path=path.substring(0,path.length()-1);
    long start = r->hasParam("start") ? r->getParam("start")->value().toInt() : 0;
    if(start<0) start=0;
    constexpr int PAGE=100;             // entradas por pagina: menos => menos freeze del OLED/lock por pedido, a cambio de mas paginas
    constexpr long MAX_START=4000;      // tope en ENTRADAS recorridas (~40 pags a PAGE=100), indep. de PAGE. shortcut: se re-salta
    if(start>MAX_START) start=MAX_START;//   O(start) por pedido con el SdLock tomado; capear acota la latencia del loop/alarma
    String j; j.reserve(PAGE*56+96);    // ~56 B/item estimado + 96 de cabecera (promedio; nombres largos pueden realocar)
    bool more=false; int n=0;
    { SdLock _sd;
      verificarSD();
      if(!sdOk){ r->send(200,"application/json","{\"err\":\"sin microSD\"}"); return; }
      File dir=SD.open(path);
      if(!dir || !dir.isDirectory()){ r->send(404,"application/json","{\"err\":\"carpeta no encontrada\"}"); return; }
      j="{\"path\":\""+jsonEscape(path)+"\",\"theme\":\""+jsonEscape(cfg.tema)+"\",\"start\":"+String(start)+",\"items\":[";
      long i=0; File e=dir.openNextFile();
      while(e){
        if(i>=start){
          if(n>=PAGE){ more=true; break; }   // hay al menos una entrada mas -> existe pagina siguiente
          String nm=String(e.name()); int b=nm.lastIndexOf('/'); if(b>=0) nm=nm.substring(b+1);
          j+=(n?",":""); j+="{\"n\":\""+jsonEscape(nm)+"\",\"d\":"+(e.isDirectory()?"1":"0")+",\"s\":"+String(e.isDirectory()?0:e.size())+",\"t\":"+String(e.getLastWrite())+"}";
          n++;
        }
        i++;
        if((i&127)==0) delay(1);   // cede CPU cada 128 entradas: evita watchdog/brownout en carpetas enormes
        e=dir.openNextFile();
      }
      dir.close();
    }
    if(start>=MAX_START) more=false;   // en el tope de navegacion no ofrecemos "siguiente" (protege el nodo)
    j+="],\"more\":"+String(more?"true":"false")+"}";
    r->send(200,"application/json",j);   // pagina acotada (<=PAGE items) -> el String cabe sobrado en RAM
  });
  // Sirve un archivo crudo (el navegador lo visualiza o descarga segun tipo)
  server.on("/sd-file",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!sdOk || !r->hasParam("path")){ r->send(400,"text/plain","falta path o sin SD"); return; }
    String path=r->getParam("path")->value();
    if(!path.startsWith("/")) path="/"+path;
    { SdLock _sd; if(!SD.exists(path)){ r->send(404,"text/plain","no encontrado"); return; } }
    // Tipo MIME segun extension (para que el navegador sepa que hacer)
    String tipo="text/plain";
    if(path.endsWith(".html")) tipo="text/html";
    else if(path.endsWith(".json")) tipo="application/json";
    else if(path.endsWith(".png")) tipo="image/png";
    else if(path.endsWith(".jpg")||path.endsWith(".jpeg")) tipo="image/jpeg";
    // shortcut: el streaming de beginResponse(SD,...) lee la SD fuera del lock (ocurre
    // tras retornar el handler). Es una descarga manual, puntual y de solo lectura;
    // si en el futuro se guardan binarios grandes, pasar a respuesta por chunks con lock.
    // Content-Disposition con el nombre real: al guardar en el telefono usa el nombre del archivo
    // y no "sd-file". 'inline' previsualiza (imagenes/txt); ?dl=1 fuerza la descarga con el nombre.
    String fn=path; { int b=fn.lastIndexOf('/'); if(b>=0) fn=fn.substring(b+1); }
    fn.replace("\"",""); fn.replace("\r",""); fn.replace("\n","");   // saneo defensivo del header
    AsyncWebServerResponse *resp=r->beginResponse(SD, path, tipo);
    if(!resp){ r->send(500,"text/plain","sin memoria para servir el archivo"); return; }   // beginResponse puede devolver null (OOM)
    String disp = r->hasParam("dl") ? "attachment" : "inline";
    resp->addHeader("Content-Disposition",disp+"; filename=\""+fn+"\"");
    r->send(resp);
  });
  server.on("/api/reiniciar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    registrar("Sistema: reinicio manual desde Ajustes");
    r->send(200,"application/json","{\"ok\":true}");
    flushLogReq=true; delay(1000); ESP.restart();
  });
  server.on("/api/bienvenida",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    r->send(200,"application/json","{\"texto\":\""+jsonEscape(cfg.bienvenida)+"\",\"alterna\":"+String(cfg.bienvenidaAlterna?"true":"false")+",\"activa\":"+String(cfg.bienvenidaActiva?"true":"false")+"}");
  });
  server.on("/api/set-bienvenida",HTTP_GET,[](AsyncWebServerRequest*r){
    if(r->hasParam("activa")) cfg.bienvenidaActiva=(r->getParam("activa")->value()=="1");
    AUTH(r);
    if(r->hasParam("texto")){ String t=r->getParam("texto")->value(); if(t.length()<=40) cfg.bienvenida=t; }
    if(r->hasParam("alterna")) cfg.bienvenidaAlterna=(r->getParam("alterna")->value()=="1");
    guardarConfig();
    r->send(200,"application/json","{\"ok\":true}");
  });
  server.on("/api/pantalla-toggle",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    extern bool pantallaOn;
    pantallaOn=!pantallaOn;
    u8g2.setPowerSave(pantallaOn?0:1);
    r->send(200,"application/json","{\"ok\":true,\"on\":"+String(pantallaOn?"true":"false")+"}");
  });
  server.on("/api/pantalla-config",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{\"cdia\":"+String(cfg.contrasteDia)+",\"cnoche\":"+String(cfg.contrasteNoche);
    j+=",\"hdia\":"+String(cfg.horaDia)+",\"hnoche\":"+String(cfg.horaNoche);
    j+=",\"apagar\":"+String(cfg.apagarHorario?"true":"false")+",\"adesde\":"+String(cfg.apagarDesde)+",\"ahasta\":"+String(cfg.apagarHasta);
    j+=",\"invertir\":"+String(cfg.invertirPantalla?"true":"false")+",\"rotacion\":"+String(cfg.rotacion)+"}";
    r->send(200,"application/json",j);
  });
  server.on("/api/set-pantalla",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(r->hasParam("cdia")) cfg.contrasteDia=constrain(r->getParam("cdia")->value().toInt(),1,255);
    if(r->hasParam("cnoche")) cfg.contrasteNoche=constrain(r->getParam("cnoche")->value().toInt(),1,255);
    if(r->hasParam("hdia")) cfg.horaDia=constrain(r->getParam("hdia")->value().toInt(),0,23);
    if(r->hasParam("hnoche")) cfg.horaNoche=constrain(r->getParam("hnoche")->value().toInt(),0,23);
    if(r->hasParam("apagar")) cfg.apagarHorario=(r->getParam("apagar")->value()=="1");
    if(r->hasParam("adesde")) cfg.apagarDesde=constrain(r->getParam("adesde")->value().toInt(),0,23);
    if(r->hasParam("ahasta")) cfg.apagarHasta=constrain(r->getParam("ahasta")->value().toInt(),0,23);
    if(r->hasParam("invertir")) cfg.invertirPantalla=(r->getParam("invertir")->value()=="1");
    bool reiniciar=false;
    if(r->hasParam("rotacion")){ int rot=r->getParam("rotacion")->value().toInt(); if(rot!=cfg.rotacion){ cfg.rotacion=rot; reiniciar=true; } }
    guardarConfig();
    r->send(200,"application/json","{\"ok\":true,\"reiniciar\":"+String(reiniciar?"true":"false")+"}");
  });
  server.on("/api/ntfy-config",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{\"activo\":"+String(cfg.ntfyActivo?"true":"false");
    j+=",\"servidor\":\""+jsonEscape(cfg.ntfyServidor)+"\"";
    j+=",\"topico\":\""+jsonEscape(cfg.ntfyTopico)+"\"";
    j+=",\"https\":"+String(cfg.ntfyHTTPS?"true":"false")+"}";
    r->send(200,"application/json",j);
  });
  server.on("/api/set-ntfy",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(r->hasParam("activo")) cfg.ntfyActivo=(r->getParam("activo")->value()=="1");
    if(r->hasParam("servidor")){ String s=r->getParam("servidor")->value(); s.trim(); cfg.ntfyServidor=s.length()>0?s:"ntfy.sh"; }
    if(r->hasParam("topico")){ String t=r->getParam("topico")->value(); t.trim(); cfg.ntfyTopico=t; }
    if(r->hasParam("https")) cfg.ntfyHTTPS=(r->getParam("https")->value()=="1");
    guardarConfig();
    r->send(200,"application/json","{\"ok\":true}");
  });
  server.on("/api/ntfy-probar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!cfg.ntfyActivo){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"ntfy desactivado\"}"); return; }
    if(cfg.ntfyTopico.length()==0){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"falta topico\"}"); return; }
    bool ok=enviarNtfy("Notificacion de prueba desde el nodo Domotica");
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo enviar (revisa internet/topico)\"}");
  });
  server.on("/api/tg-config",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    String j="{\"activo\":"+String(cfg.tgActivo?"true":"false");
    j+=",\"token_set\":"+String(cfg.tgToken.length()?"true":"false");   // el token no viaja al navegador (solo escritura)
    j+=",\"chatid\":\""+jsonEscape(cfg.tgChatId)+"\"}";
    r->send(200,"application/json",j);
  });
  server.on("/api/set-tg",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(r->hasParam("activo")) cfg.tgActivo=(r->getParam("activo")->value()=="1");
    if(r->hasParam("token")){ String t=r->getParam("token")->value(); t.trim(); if(t.length()) cfg.tgToken=t; }   // vacio = mantener el actual
    if(r->hasParam("chatid")){ String c=r->getParam("chatid")->value(); c.trim(); cfg.tgChatId=c; }
    guardarConfig();
    r->send(200,"application/json","{\"ok\":true}");
  });
  server.on("/api/tg-probar",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    if(!cfg.tgActivo){ r->send(400,"application/json","{\"ok\":false,\"msg\":\"telegram desactivado\"}"); return; }
    bool ok=enviarTelegram("Notificacion de prueba desde el nodo Domotica");
    r->send(200,"application/json", ok?"{\"ok\":true}":"{\"ok\":false,\"msg\":\"no se pudo (revisa token/chatid/internet)\"}");
  });
    server.on("/api/reset-total",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    SdLock _sd;
    registrarNivel(2,"RESET TOTAL solicitado - borrando toda la configuracion");
    // Borrar flash (config + wifi + criticos si existen)
    prefs.begin("cfg",false); prefs.clear(); prefs.end();
    prefs.begin("wifi",false); prefs.clear(); prefs.end();
    { Preferences p; p.begin("reglasfx",false); p.clear(); p.end(); }   // reglas fijadas en memoria interna
    // Borrar archivos de la SD (config, reglas, dispositivos, comandos, log)
    if(sdOk){
      // Config
      if(SD.exists(CFG_PATH)) SD.remove(CFG_PATH);
      if(SD.exists(OWNER_PATH)) SD.remove(OWNER_PATH);   // la SD queda sin dueño (se reclama al reiniciar)
      if(SD.exists(CMDS_PATH)) SD.remove(CMDS_PATH);
      if(SD.exists(LOG_PATH)) SD.remove(LOG_PATH);
      if(SD.exists(LOG_OLD_PATH)) SD.remove(LOG_OLD_PATH);
      // Borrar carpeta de reglas
      File dirR=SD.open(REGLAS_DIR);
      if(dirR){ File e=dirR.openNextFile();
        while(e){ String n=String(e.name()); e.close();
          SD.remove(("/ESP32_Autom_rules/"+slugDe(n)+".txt").c_str()); e=dirR.openNextFile(); }
        dirR.close(); }
      // Borrar carpeta de dispositivos IR
      File dirD=SD.open(DIR_BASE);
      if(dirD){ File e=dirD.openNextFile();
        while(e){ String n=String(e.name()); e.close();
          SD.remove((String(DIR_BASE)+"/"+slugDe(n)+".txt").c_str()); e=dirD.openNextFile(); }
        dirD.close(); }
    }
    r->send(200,"application/json","{\"ok\":true}");
    delay(1500); ESP.restart();
  });
    server.on("/api/ack-estado",HTTP_GET,[](AsyncWebServerRequest*r){
    AUTH(r);
    // El resultado lo fija gestionarAckChat() desde el loop (persistente para la UI)
    String estado;
    if(ultEnvioResultado==2) estado="confirmado";
    else if(ultEnvioResultado==3) estado="timeout";
    else if(ultEnvioResultado==1 || esperandoAck) estado="esperando";
    else estado="inactivo";
    r->send(200,"application/json","{\"estado\":\""+estado+"\"}");
  });
  server.onNotFound([](AsyncWebServerRequest*r){ r->send(404,"text/plain","No encontrado"); });
  // Watchdog del loop: si el loop se cuelga mas de DIAG_WDT_SEG s, el nodo se
  // reinicia y en el proximo arranque queda registrado como "watchdog de tarea".
#if ESP_IDF_VERSION_MAJOR >= 5
  esp_task_wdt_config_t wdtCfg = { DIAG_WDT_SEG*1000, 0, true };
  if(esp_task_wdt_init(&wdtCfg)!=ESP_OK) esp_task_wdt_reconfigure(&wdtCfg);
#else
  esp_task_wdt_init(DIAG_WDT_SEG, true);
#endif
  esp_task_wdt_add(NULL);   // vigilar la tarea del loop

  server.begin();

  String motivo = motivoReset();
  // Si el reset fue por crash/watchdog/brownout, es un ERROR; si no, INFO
  if(motivo.indexOf("PANIC")>=0 || motivo.indexOf("watchdog")>=0 || motivo.indexOf("BROWNOUT")>=0)
    registrarNivel(2, "Sistema reiniciado: " + motivo);
  else
    registrarNivel(0, "Sistema iniciado: " + motivo);

  purgarLogsViejos();   // borra logs (actual y _old) con mas de ~1 año de antiguedad

  char lip[24]; snprintf(lip,sizeof(lip),"http://%s",ipTexto.c_str());
  mostrar("Web lista", modoRed==MODO_STA?"Modo NORMAL":"Modo AP", "Entrar a:", lip);
}

// --- Actualizacion de firmware desde la microSD (OTA interno) ---
// Lee /firmware.bin de la SD, verifica MD5 si existe /firmware.md5, lo graba en la
// particion OTA inactiva y reinicia. Si algo falla, NO cambia de particion: el nodo
// sigue con el firmware actual (la escritura OTA nunca toca la particion en ejecucion).
void mostrarErrorFW(const String& txt){
  registrarNivel(1,"FW: "+txt);
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x12_tr);
  u8g2.drawStr(0,20,"Error al"); u8g2.drawStr(0,36,"actualizar FW"); u8g2.sendBuffer();
  delay(2500);
}
void actualizarFirmwareSD(){
  if(!sdOk){ mostrarErrorFW("sin SD"); return; }
  if(Update.isRunning()){ mostrarErrorFW("otra actualizacion en curso"); return; }   // una subida por el portal esta usando Update
  SdLock _sd;
  if(!SD.exists("/firmware.bin")){ mostrarErrorFW("no hay /firmware.bin"); return; }
  File f=SD.open("/firmware.bin", FILE_READ);
  if(!f){ mostrarErrorFW("no se pudo abrir el .bin"); return; }
  size_t sz=f.size();
  if(sz < 200000){ f.close(); mostrarErrorFW("binario sospechosamente chico"); return; }  // sanity minimo
  // MD5 OBLIGATORIO: sin una suma valida en /firmware.md5 NO se instala (protege ante un .bin
  // corrupto por el bus SD). Se lee y valida ANTES de grabar; Update rechaza la imagen en end()
  // si el MD5 no coincide, asi nunca se cambia a una particion corrupta.
  String md5h="";
  if(SD.exists("/firmware.md5")){
    File m=SD.open("/firmware.md5", FILE_READ);
    if(m){ String s=m.readStringUntil('\n'); m.close(); s.trim(); s.toLowerCase();
      if(s.length()>=32){ String h=s.substring(0,32); bool hex=true;
        for(int i=0;i<32;i++){ char c=h[i]; if(!((c>='0'&&c<='9')||(c>='a'&&c<='f'))){ hex=false; break; } }
        if(hex) md5h=h; } }
  }
  if(md5h==""){ f.close(); mostrarErrorFW("falta /firmware.md5 valido"); return; }
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x12_tr);
  u8g2.drawStr(0,20,"Actualizando"); u8g2.drawStr(0,36,"firmware..."); u8g2.sendBuffer();
  if(!Update.begin(sz)){ f.close(); mostrarErrorFW(String("begin: ")+Update.errorString()); return; }
  otaSDActiva=true;   // OTA por SD activa: una subida por portal concurrente se rechaza
  Update.setMD5(md5h.c_str());   // Update rechaza la imagen en end() si la suma no coincide
  Update.onProgress([](size_t done,size_t total){
    esp_task_wdt_reset();   // el grabado puede tardar >60 s con una SD lenta: alimentar el watchdog
    static int ult=-1; int pct=total?(int)(done*100/total):0;
    if(pct!=ult){ ult=pct; u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x12_tr);
      u8g2.drawStr(0,20,"Actualizando FW"); char b[16]; snprintf(b,sizeof(b),"%d%%",pct); u8g2.drawStr(0,40,b); u8g2.sendBuffer(); }
  });
  size_t escrito=Update.writeStream(f);
  f.close();
  if(escrito!=sz){ Update.abort(); otaSDActiva=false; mostrarErrorFW("escritura incompleta"); return; }
  if(!Update.end(true)){ otaSDActiva=false; mostrarErrorFW(String("end: ")+Update.errorString()); return; }  // MD5/checksum invalido => no cambia de particion
  // Exito: renombrar el .bin para no re-flashear en bucle al reiniciar.
  if(SD.exists("/firmware.bin.done")) SD.remove("/firmware.bin.done");
  SD.rename("/firmware.bin", "/firmware.bin.done");
  registrar("FW: actualizacion OK, reiniciando");
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x12_tr);
  u8g2.drawStr(0,20,"Firmware OK"); u8g2.drawStr(0,40,"Reiniciando..."); u8g2.sendBuffer();
  delay(1200);
  ESP.restart();
}

void loop(){
  diagLatido(FASE_LOOP);   // migas de pan + alimenta el watchdog
  procesarEscuchaIR();
  actualizarTemperatura();
  rtcDiag.fase=FASE_ALARMA; procesarAlarma();
  rtcDiag.fase=FASE_LORA;   procesarLoRa();
  rtcDiag.fase=FASE_LOOP;
  gestionarReintentoCmd();
  gestionarRelayPend();
  gestionarFwdCola();
  gestionarWebTx();
  gestionarAckChat();
  gestionarReleTimer();
  evaluarPinesSenal();
  rtcDiag.fase=FASE_REGLAS; evaluarReglas();
  rtcDiag.fase=FASE_OLED;   gestionarPantalla();
  rtcDiag.fase=FASE_LOOP;
  gestionarNotifMensajes();
  resyncPeriodico();
  ntpBootSync();   // sincroniza la hora por NTP una vez, poco despues de arrancar y conectarse
  static uint32_t ultChequeoRam=0;
  if(millis()-ultChequeoRam > 30000){
    ultChequeoRam=millis();
    if(ESP.getFreeHeap() < 20000) registrarNivel(1, "Memoria baja: "+String(ESP.getFreeHeap())+" bytes");
  }
  avisoSensorDesconectado();
  gestionarFinIncendio();
  gestionarAvisoIncendio();
  // En el loop, después de avisoSensorDesconectado():
  if(pitidoDescHasta>0 && millis()>pitidoDescHasta && estadoAlarma!=AL_ALARMA){
    digitalWrite(BUZZER_PIN,LOW); pitidoDescHasta=0;
  }
  // Pedidos diferidos desde la tarea web (se hacen aca, en el loop, para no tocar
  // reglasRAM ni la SD/log desde la tarea async)
  rtcDiag.fase=FASE_SD;
  if(recargarReglasPend){ recargarReglasPend=false; cargarReglasRAM(); }
  if(apStaCambioPend){ apStaCambioPend=false; aplicarApSimultaneo(); }   // prender/apagar AP concurrente (fuera de la tarea web)
  if(fwUpdatePend){ fwUpdatePend=false; actualizarFirmwareSD(); }         // actualizar firmware desde la SD (bloqueante, termina en reinicio)
  if(fwHttpReboot){ fwHttpReboot=false; flushLogPend(); delay(800);   // volcar el log pendiente a la SD AHORA (el reinicio no deja que el loop lo procese despues)
    // Cortar WiFi (AP y STA) antes de reiniciar: ya recibimos e instalamos el .bin, asi que nadie
    // puede colarse a tocar nada en el instante del reinicio. Los servicios WiFi vuelven solos al bootear.
    WiFi.softAPdisconnect(true); WiFi.disconnect(true,false); WiFi.mode(WIFI_OFF); delay(150);
    ESP.restart(); }  // reinicio tras OTA por el portal (deja que la respuesta HTTP salga)
  if(flushLogReq){ flushLogReq=false; flushLogPend(); }
  // Volcado periodico del log INFO acumulado en RAM (un solo acceso SD por lote)
  if(logPendCant>0 && millis()-ultFlushLog > FLUSH_LOG_INTERVALO) flushLogPend();
  rtcDiag.fase=FASE_LOOP;

  // Boton BOOT (multifuncion):
  //  - toque corto: si la alarma esta enclavada, la resetea (ver procesarAlarma); si no, y dura <=2s, dispara reglas de automatismo con disparador BOOT
  //    (entre 2 y 3 s hay una zona muerta a proposito, para no disparar por accidente cerca de la ventana de AP+STA)
  //  - mantener 3 a 10 s y SOLTAR: activa el modo AP+STA (AP propio junto al WiFi, sin reiniciar)
  //  - mantener 13 a 20 s y SOLTAR: fuerza modo AP y reinicia (recuperar acceso sin portal)
  //  - mantener 30 a 40 s y SOLTAR: restablece credenciales admin/ESP32SNPP
  // El OLED muestra el mensaje y una cuenta atras en cada ventana; un pitido avisa
  // al abrirse cada ventana (3 s, 13 s y 30 s).
  static uint32_t bootHoldInicio=0; static bool bootAvisoAP=false, bootAviso13=false, bootAviso30=false; static int bootUltCuenta=-1; static bool bootEraAlarma=false;
  if(digitalRead(BOOT_PIN)==LOW){
    if(bootHoldInicio==0){ bootHoldInicio=millis(); bootAvisoAP=false; bootAviso13=false; bootAviso30=false; bootUltCuenta=-1;
      // Si al apretar habia alarma sonando, el toque corto sirve para silenciar (procesarAlarma): no dispara reglas BOOT.
      bootEraAlarma=(estadoAlarma==AL_ALARMA || alarmaEnclavada || hayAlertaIncendio()); }
    else {
      uint32_t held=millis()-bootHoldInicio;
      if(!bootAvisoAP && held>=3000){ bootAvisoAP=true; digitalWrite(BUZZER_PIN,HIGH); delay(120); digitalWrite(BUZZER_PIN,LOW); }
      if(!bootAviso13 && held>=13000){ bootAviso13=true; digitalWrite(BUZZER_PIN,HIGH); delay(120); digitalWrite(BUZZER_PIN,LOW); }
      if(!bootAviso30 && held>=30000){ bootAviso30=true; digitalWrite(BUZZER_PIN,HIGH); delay(120); digitalWrite(BUZZER_PIN,LOW); }
      // El aviso de incendio (local o remoto) tiene prioridad sobre la cuenta atras del
      // boton: durante un incendio no dibujamos el overlay (la accion al soltar sigue igual).
      bool fuego = (estadoAlarma==AL_ALARMA) || hayAlertaIncendio();
      if(!fuego && held>=3000 && held<10000){        // ventana de AP+STA: cuenta 7..1
        int c=10-(int)(held/1000);
        if(c!=bootUltCuenta){ bootUltCuenta=c; pantBootMensaje("Suelte para activar","AP+STA",c); }
        bootOverlay=true;
      } else if(!fuego && held>=13000 && held<20000){ // ventana de forzar AP: cuenta 7..1
        int c=20-(int)(held/1000);
        if(c!=bootUltCuenta){ bootUltCuenta=c; pantBootMensaje("Suelte: reiniciar","en modo AP",c); }
        bootOverlay=true;
      } else if(!fuego && held>=30000 && held<40000){ // ventana de credenciales: cuenta 10..1
        int c=40-(int)(held/1000);
        if(c!=bootUltCuenta){ bootUltCuenta=c; pantBootMensaje("Suelte para resetear","credenciales",c); }
        bootOverlay=true;
      } else {                                        // fuera de ventana o en incendio: pantallas normales
        bootOverlay=false; bootUltCuenta=-1;
      }
    }
  } else {
    if(bootHoldInicio!=0){
      uint32_t held=millis()-bootHoldInicio;
      if(held<=2000){
        // Toque corto con la alarma en reposo: dispara reglas de automatismo con disparador BOOT.
        // Doble guarda: bootEraAlarma cubre una alerta remota activa al presionar; alarmaSilenciadaBoot
        // cubre el caso de alarma LOCAL, que procesarAlarma() resetea antes en este mismo ciclo del loop.
        if(!bootEraAlarma && !alarmaSilenciadaBoot) dispararReglaBoot();
      }
      else if(held>=3000 && held<10000){
        // Activa el modo AP+STA sin reiniciar (levanta el AP propio junto al STA).
        // El loop aplica el cambio via apStaCambioPend (igual que el boton del portal).
        cfg.apSimultaneo=true; guardarConfig(); apStaCambioPend=true;
        // Si ya esta en STA, el AP propio se levanta al instante; si esta en AP puro,
        // el flag queda guardado y se aplica cuando el nodo se conecte a un WiFi.
        bool enSta = (modoRed==MODO_STA);
        u8g2.clearBuffer(); u8g2.setDrawColor(1); u8g2.setFont(u8g2_font_6x12_tr);
        { const char* t="AP+STA activado"; int w=u8g2.getStrWidth(t); u8g2.drawStr((128-w)/2,30,t); }
        { const char* t = enSta ? "AP propio listo" : "al conectar al WiFi"; int w=u8g2.getStrWidth(t); u8g2.drawStr((128-w)/2,48,t); }
        u8g2.sendBuffer();
        digitalWrite(BUZZER_PIN,HIGH); delay(120); digitalWrite(BUZZER_PIN,LOW);
      }
      else if(held>=13000 && held<20000){ forzarModoAPyReiniciar("boton BOOT 13-20s"); }   // reinicia, no retorna
      else if(held>=30000 && held<40000){
        // aviso breve en el OLED (no reinicia; las credenciales vuelven a admin/ESP32SNPP)
        u8g2.clearBuffer(); u8g2.setDrawColor(1); u8g2.setFont(u8g2_font_6x12_tr);
        { const char* t="Credenciales"; int w=u8g2.getStrWidth(t); u8g2.drawStr((128-w)/2,24,t); }
        { const char* t="restablecidas"; int w=u8g2.getStrWidth(t); u8g2.drawStr((128-w)/2,42,t); }
        u8g2.sendBuffer();
        resetCredenciales("boton BOOT 30-40s");
        for(int k=0;k<3;k++){ digitalWrite(BUZZER_PIN,HIGH); delay(200); digitalWrite(BUZZER_PIN,LOW); delay(150); }  // feedback
      }
    }
    bootHoldInicio=0; bootAvisoAP=false; bootAviso13=false; bootAviso30=false; bootUltCuenta=-1; bootOverlay=false; alarmaSilenciadaBoot=false;
  }

  static uint32_t ultGestHW=0;
  if(millis()-ultGestHW>1000){ ultGestHW=millis(); gestionarPantallaHW(); }
  delay(20);
}