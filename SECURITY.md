# Política de seguridad — Wali Link

Gracias por ayudar a mantener **Wali Link** seguro.

## Versiones soportadas

Se da soporte de seguridad a la **última versión** publicada del firmware. La versión instalada se muestra en el pie del portal web y en la pantalla «Sistema» del OLED (formato `AAMMDD.HHMM`). Antes de reportar, verificá que estés en la versión más reciente.

## Cómo reportar una vulnerabilidad

Por ahora los reportes se reciben como **issues** en cualquiera de los dos repositorios del proyecto:

- **GitHub:** https://github.com/JamilMGomez/wali-link/issues
- **GitLab:** https://gitlab.com/JamilGomez/wali-link/-/issues

Al abrir el issue, incluí en lo posible:

- Una descripción clara del problema y su impacto.
- Los pasos para reproducirlo (versión del firmware, modo de red usado —AP, STA o AP+STA—, y qué se hizo).
- Si corresponde, una propuesta de mitigación o parche.

> **Nota:** si el problema expone datos sensibles (por ejemplo, credenciales o tokens), evitá incluir esos valores reales en el issue. Describí el problema sin publicar el secreto.

Más adelante es posible que se habilite un **correo dedicado** para reportes privados; mientras tanto, los issues son la vía oficial.

## Alcance

Wali Link es un **proyecto educativo** y se entrega «tal cual», sin garantía (ver la licencia GPLv3 y la sección «Acerca de» del portal). **No está certificado como sistema de detección de incendios** ni sustituye a los equipos homologados. Aun así, los reportes de seguridad son bienvenidos y se atienden según la disponibilidad del autor.

## Buenas prácticas para quien instala el sistema

- Cambiá las **credenciales de fábrica** del portal (`admin` / `ESP32SNPP`) en el primer uso.
- La actualización de firmware por el portal solo se admite **por la red propia del nodo (AP)** y con verificación **MD5**.
- Los mensajes **LoRa** viajan por radio sin cifrado: no envíes datos sensibles por esa vía.
- Mantené seguro el acceso físico al nodo y a su microSD (contienen la configuración, incluidas credenciales y tokens).
