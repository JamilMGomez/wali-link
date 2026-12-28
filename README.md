
# Wali Link

**Sistema de automatización, alarma y monitoreo para aulas y laboratorios, sobre ESP32 + LoRa 433 MHz.**

Licencia: [GPLv3](LICENSE) · Plataforma: LilyGO TTGO T3 (ESP32 + SX1278) · Firmware: PlatformIO / Arduino

<!--
  📷 IMAGEN SUGERIDA: una foto del nodo armado o una captura del portal.
  Guardá la imagen en docs/img/ y descomentá la línea de abajo (ajustá el nombre):
-->
<!-- ![Wali Link](docs/img/portada.png) -->

<img width="1920" height="1080" alt="CollageProyecto" src="https://github.com/user-attachments/assets/d0466c25-673e-4bd9-8e69-241b11ddb44e" />


## 1. Introducción

**Wali Link** es un sistema de automatización y monitoreo pensado para aulas y laboratorios. Corre sobre un nodo LilyGO TTGO T3 (microcontrolador ESP32 con radio LoRa de 433 MHz) y se opera por completo desde un **portal web** que se abre en el navegador de una computadora o un celular, sin necesidad de instalar ninguna aplicación.

El sistema fue diseñado para cubrir tres necesidades en un entorno educativo o de taller:

- **Protección contra incendios:** vigila sensores de humo, temperatura y llama, y dispara una alarma local; además comparte las alertas con otros nodos por radio.
- **Automatización:** permite crear reglas del tipo «cuando pasa *esto* y se cumplen *estas condiciones*, hacé *esto otro*» (por horario, temperatura, señales de entrada, comandos LoRa, etc.).
- **Control de equipos:** maneja televisores y aires acondicionados por infrarrojo, acciona relés y envía notificaciones a servicios externos (Telegram, ntfy).

Está preparado para funcionar con **varios nodos** que comparten el mismo firmware y se diferencian por su configuración (por ejemplo: *Aula PLC*, *Aula de Robótica* y *Secretaría*), comunicados entre sí por LoRa aunque no haya WiFi ni internet de por medio.

El nombre une **Wali** (ولي, «guardián» o «protector» en árabe, con un guiño a *Wall-E*) y **Link** (el enlace por radio entre los nodos): *un guardián que mantiene todo conectado.*

### Características principales

- Portal web responsivo servido desde el propio nodo (modos Punto de Acceso, cliente WiFi o ambos a la vez).
- Alarma de incendio con sensores en vivo, prealarma, silenciado temporal e historial.
- Motor de reglas de automatización (disparadores, condiciones y acciones).
- Comunicación LoRa entre nodos: mensajes, comandos y avisos de emergencia.
- Control por infrarrojo (aprendizaje de controles, aires por protocolo, importación).
- Notificaciones a Telegram y ntfy.
- Registro de eventos y explorador de la microSD.
- Actualización de firmware **por microSD** o **por el portal web** (OTA), sin reconectar el cable.

> 📖 El uso detallado del portal está en el **manual de usuario** (`Manual_Wali_Link.docx`).

<!--
  📷 IMAGEN SUGERIDA: captura del portal (pestaña Alarma o Estado).
-->
<!-- ![Portal web](docs/img/portal.png) -->

<img width="1080" height="1080" alt="CollageScreenshots" src="https://github.com/user-attachments/assets/fedca3fd-6fb4-4221-867a-f1e723df34bd" />

---

## 2. Hardware

| Componente | Detalle |
|---|---|
| Nodo | LilyGO TTGO T3 (ESP32 + radio LoRa SX1278, 433 MHz) |
| Pantalla | OLED integrada (SSD1306) |
| Almacenamiento | microSD (configuración, reglas, registros y firmware OTA) |
| Sensores | Humo (MQ-2), temperatura, llama (según el nodo) |
| Salidas | Relé, salida auxiliar, emisor infrarrojo |

<!--
  📷 IMAGEN SUGERIDA: diagrama de pines o foto del tablero.
-->
<!-- ![Hardware](docs/img/hardware.png) -->

<img width="5476" height="5307" alt="Placa 1 - PROYECTO GENERAL ORIGINAL - Sala PLC" src="https://github.com/user-attachments/assets/e4957655-3b1d-4fec-850d-a7c92b90e3a6" />

---

## 3. Instalación del entorno (VS Code + PlatformIO)

El proyecto se compila con **PlatformIO** sobre **Visual Studio Code**.

1. **Instalá Visual Studio Code.** Descargalo de [code.visualstudio.com](https://code.visualstudio.com/) e instalalo con las opciones por defecto.
2. **Instalá la extensión PlatformIO IDE.** En VS Code, abrí el panel de extensiones (`Ctrl+Shift+X`), buscá **PlatformIO IDE** y hacé clic en *Install*. La primera vez descarga su núcleo; esperá a que termine (puede tardar varios minutos) y reiniciá VS Code si lo pide.
3. **Abrí el proyecto.** `File > Open Folder…` y elegí la carpeta del proyecto (la que contiene `platformio.ini`). PlatformIO la reconoce automáticamente.
4. **Dejá que resuelva las dependencias.** En la primera compilación, PlatformIO descarga el framework de ESP32 y las librerías declaradas en `platformio.ini`. Necesitás conexión a internet solo esta vez.

> El entorno de compilación (placa, framework y esquema de particiones) ya viene definido en `platformio.ini`. El esquema usado es `min_spiffs.csv`, necesario para dejar lugar a las dos particiones de aplicación que permiten la actualización OTA.

<!--
  📷 IMAGEN SUGERIDA: VS Code con la barra de PlatformIO (botones ✓ Build y → Upload).
-->
<!-- ![PlatformIO en VS Code](docs/img/platformio.png) -->

### Compilar y cargar el firmware (primera vez, por USB)

1. Conectá el nodo a la computadora por USB.
2. **Compilá:** hacé clic en el botón ✓ (*Build*) de la barra inferior de PlatformIO, o ejecutá en la terminal de PlatformIO:
   ```bash
   pio run -e ttgo-lora32
   ```
3. **Cargá por USB:** hacé clic en el botón → (*Upload*), o ejecutá:
   ```bash
   pio run -e ttgo-lora32 --target upload
   ```
4. Al terminar, el nodo se reinicia y queda listo. Conectate a su red WiFi y abrí el portal en `192.168.4.1` (ver el manual, sección «Formas de conexión»).

> **Nota (Windows / PowerShell):** si el comando `pio` no se reconoce, usá el botón de PlatformIO en VS Code, o abrí la terminal propia de PlatformIO (ícono de PlatformIO > *Miscellaneous > New Terminal*). Como alternativa, el ejecutable suele estar en
> `C:\Users\<usuario>\.platformio\penv\Scripts\pio.exe`.

---

## 4. Guía de actualización

Hay dos formas de actualizar el firmware. Después de la primera carga por USB, lo normal es usar la **actualización por microSD (OTA)**, que no requiere volver a conectar el cable.

### Opción A — Por USB

Repetí los pasos de *Compilar y cargar* de la sección 3. Útil durante el desarrollo o si la actualización OTA no está disponible.

### Opción B — Por microSD (OTA, recomendada en campo)

1. **Compilá** el firmware (sección 3). El binario queda en:
   ```
   .pio/build/ttgo-lora32/firmware.bin
   ```
2. **Calculá su MD5** (verificación de integridad, recomendado). En PowerShell:
   ```powershell
   Get-FileHash .\.pio\build\ttgo-lora32\firmware.bin -Algorithm MD5
   ```
   En Linux/macOS:
   ```bash
   md5sum .pio/build/ttgo-lora32/firmware.bin
   ```
3. **Copiá los archivos a la raíz de la microSD:**
   - `firmware.bin` (obligatorio).
   - `firmware.md5` (opcional pero recomendado): un archivo de texto que contenga **solo** la suma MD5 en hexadecimal del paso anterior.
4. **Insertá la microSD** en el nodo.
5. En el portal, abrí **Ajustes > Sistema > Actualizar firmware**. Tocá **Comprobar**: el portal confirma que encontró `firmware.bin` (y si hay MD5, que se verificará). Luego tocá **Instalar**.
6. **No cortes la energía durante el proceso.** El nodo graba la imagen, la verifica y se reinicia con la versión nueva.

> **Seguridad ante fallos:** si la imagen no coincide con su MD5 o la grabación falla, el nodo **no** cambia de partición y sigue arrancando con el firmware anterior. Tras una actualización exitosa, `firmware.bin` se renombra a `firmware.bin.done` para no reinstalarlo en bucle.

### Opción C — Por el portal web (sin microSD)

Pensada para actualizar desde el celular sin desmontar el tablero. Por seguridad tiene estas restricciones:

- Solo disponible **conectado a la red propia del nodo (AP)**, no por WiFi/router.
- El **MD5 es obligatorio**: primero se carga el `firmware.md5` y después el `firmware.bin`.
- **Un solo dispositivo a la vez** puede subir una actualización.

Pasos:

1. **Compilá** el firmware (sección 3) y **calculá su MD5** (comandos de la Opción B). Guardá la suma en un archivo de texto `firmware.md5` (solo los 32 caracteres hex).
2. Conectate a la **red WiFi propia del nodo** y abrí el portal en `192.168.4.1`.
3. En **Ajustes > Sistema > Actualizar firmware desde el portal**: cargá primero el `firmware.md5` y tocá **Cargar MD5**; luego elegí el `firmware.bin` y tocá **Subir e instalar**.
4. Seguí la barra de progreso. Al terminar, el nodo verifica el MD5, corta el WiFi, se reinicia con la versión nueva y los servicios vuelven solos. **No cortes la energía durante el proceso.**

> Si la subida se interrumpe (se corta la red o se cierra la página), la actualización se **cancela** y el nodo sigue con el firmware anterior; el próximo intento parte limpio.

La versión instalada se muestra en el pie del portal y en la pantalla «Sistema» del OLED (formato `AAMMDD.HHMM`).

---

## 5. Licencia

Este proyecto se distribuye bajo la **Licencia Pública General de GNU, versión 3 (GPLv3)**. Podés usarlo, estudiarlo, modificarlo y redistribuirlo bajo esos términos. Se entrega **sin ninguna garantía**. El texto completo está en el archivo [`LICENSE`](LICENSE).

Wali Link es un proyecto educativo. **No está certificado como sistema de detección de incendios** ni reemplaza a los equipos homologados; no debe usarse como único medio de protección de personas o bienes.

### Librerías de terceros (third-party notices)

Wali Link (GPLv3) incorpora librerías de código abierto, cada una bajo su propia licencia. GPLv3 es compatible con todas ellas. Los derechos de autor y las licencias pertenecen a sus respectivos proyectos:

| Librería | Licencia | Proyecto |
|---|---|---|
| Arduino core para ESP32 | LGPL-2.1 / Apache-2.0 | https://github.com/espressif/arduino-esp32 |
| ESPAsyncWebServer | LGPL-3.0 | https://github.com/ESP32Async/ESPAsyncWebServer |
| AsyncTCP | LGPL-3.0 | https://github.com/ESP32Async/AsyncTCP |
| IRremoteESP8266 | LGPL-2.1 | https://github.com/crankyoldgit/IRremoteESP8266 |
| U8g2 | BSD-2-Clause | https://github.com/olikraus/u8g2 |
| arduino-LoRa | MIT | https://github.com/sandeepmistry/arduino-LoRa |
| RTClib (Adafruit) | MIT | https://github.com/adafruit/RTClib |
| DallasTemperature | LGPL-2.1 | https://github.com/milesburton/Arduino-Temperature-Control-Library |
| OneWire | permisiva (tipo MIT) | https://github.com/PaulStoffregen/OneWire |

> Las versiones exactas de cada librería están en `platformio.ini`. Las marcas y nombres de terceros (Telegram, ntfy, etc.) pertenecen a sus dueños; su mención no implica afiliación. *"Wall-E"* es marca de Disney/Pixar: el nombre *Wali Link* solo hace un guiño y no tiene relación con ellos.

**Uso de radio:** el módulo LoRa opera en 433 MHz (banda ISM). Su uso debe respetar la normativa local de radiocomunicaciones (en Paraguay, la CONATEL), incluidos los límites de potencia y de ciclo de trabajo.

---

## 6. Seguridad y privacidad

- **Reportar una vulnerabilidad:** ver [`SECURITY.md`](SECURITY.md) (por ahora, vía *issues* en GitHub o GitLab).
- **Privacidad:** Wali Link funciona de forma local, no tiene servidores propios ni telemetría. Lo que sale del nodo lo hace solo si vos lo configurás (notificaciones a Telegram/ntfy, hora por NTP). El detalle completo está en la sección «Acerca de» del portal.
- Cambiá las **credenciales de fábrica** (`admin` / `ESP32SNPP`) en el primer uso.

---

## 7. Autor

Desarrollado por **Jamil Mohamad Messelmani Gómez**
Técnico Superior en Mecatrónica Industrial — SNPP, Hernandarias (Paraguay).

- GitHub: https://github.com/JamilMGomez
- GitLab: https://gitlab.com/JamilGomez
