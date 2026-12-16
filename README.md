<div align="center">

<h1>NotAutopilot · openpilot 1.0</h1>

<p>
  <b>Asistencia a la conducción para el Tesla Model S pre-Autopilot (2012–2014), sobre openpilot 1.0.</b>
  <br>
  Mantenimiento de carril, control de crucero y monitorización del conductor para los Model S que salieron de fábrica sin hardware de Autopilot.
</p>

Rama `nap-v1.0` de [valerito/nap-openpilotv1](https://github.com/valerito/nap-openpilotv1): port de [NotAutopilot](https://github.com/NotAutopilot/openpilot) (`nap-release`, basado en openpilot 0.11.1) a [openpilot v1.0](https://github.com/commaai/openpilot/releases/tag/v1.0).

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

</div>

---

> **Estado: pendiente de prueba en coche.** Todo está probado en simulación (tests de seguridad, simulación del proceso del coche con CAN sintético, firmware del panda compilado), pero todavía no se ha conducido. Pruébalo por fases (ver [Plan de pruebas](#plan-de-pruebas)).

## Instalación

En el comma 3X o comma four, durante la configuración o en *Ajustes → Software → rama personalizada*:

```
https://installer.comma.ai/valerito/nap-openpilotv1/nap-v1.0
```

En el primer arranque el comma se actualiza a **AGNOS 20.8** (NAP 0.11 usaba AGNOS 17.2). Tarda unos minutos y reinicia solo.

## Hardware

1. **Tesla Model S 2012–2014 pre-AP** (sin ECU de Autopilot, sin cámara ni radar de fábrica)
2. **comma 3X** o **comma four**. El comma 3 (tici) no está soportado: el arranque lo bloquea.
3. **Arnés Tesla Model S HW1**
4. **[Comma Pedal](https://github.com/commaai/openpilot/wiki/Comma-Pedal)** *(opcional)*: para que openpilot controle el acelerador y la regeneración
5. **Radar Bosch** *(opcional)*: para seguir al coche de delante con radar además de con la cámara

## Cómo funciona

| | Sin Comma Pedal (por defecto) | Con Comma Pedal |
|---|---|---|
| Un tirón de la palanca de crucero | Solo volante | Solo volante |
| Doble tirón | Volante + crucero original de Tesla, que NAP activa imitando la palanca | Volante + velocidad de openpilot a través del pedal (acelera y regenera, **no frena con los frenos**) |
| Freno | El crucero de Tesla se desactiva, el volante sigue activo | Se desactiva solo la velocidad, el volante sigue activo |
| Empujar la palanca, puerta abierta, salir de D, mano en el volante | Desactiva todo | Desactiva todo |

### Autospeed (novedad de openpilot 1.0)

En openpilot 1.0 el modelo de conducción decide la velocidad: se para en semáforos en rojo, reduce en curvas y se adapta al tráfico. En esta rama:

- **Sin pedal** no aplica: la velocidad la lleva el crucero de Tesla.
- **Con pedal** es **opcional y viene desactivado** (*Ajustes → NAP → Autospeed (Pedal)*). El pedal solo puede regenerar (≈ −1,5 m/s²) y no puede detener el coche: con Autospeed activado **tienes que frenar tú** para parar en un semáforo (aparece la alerta "Max Regen Being Used"). Desactivado, el control es un ACC clásico (velocidad fijada + coche de delante), como en NAP 0.11.

## Ajustes NAP

Panel *NAP* en los ajustes, tanto en la interfaz del comma 3X como en la del comma four.

| Ajuste | Por defecto | Para qué sirve |
|---|---|---|
| Force Pre-AP | Activado | Identifica el coche como Model S pre-AP sin intentar reconocerlo (un pre-AP no se puede identificar de forma fiable) |
| Pedal Interceptor | Desactivado | Activa el Comma Pedal. Requiere reiniciar |
| Adaptive Accel Limits | Activado | Limita la aceleración cerca del coche de delante para evitar oscilaciones |
| Autospeed (Pedal) | Desactivado | Autospeed de openpilot 1.0 con el pedal (ver arriba) |
| Follow Distance | 4 | Distancia de seguimiento 1–7 (0,7 s a 1,9 s). La rueda de la palanca la cambia |
| Pedal CAN Bus | Bus 2 | Bus donde está conectado el pedal |
| Pedal Calibration | — | Calibración del pedal. Sin calibrar, el control longitudinal no se activa |
| Radar / Behind Nosecone / Offset | Desactivado | Radar Bosch, posición tras el morro y desplazamiento lateral |
| Calibrate / Test Radar | — | Herramientas del radar |
| Flash / Backup / Restore EPAS | — | Gestión del firmware de la dirección asistida (EPAS) |

## Cambios respecto a NotAutopilot 0.11 (`nap-release`)

### Base

- openpilot **0.11.1 → 1.0** (≈1.300 commits de upstream): Autospeed, nuevo modelo, personalidades de conducción retocadas, detección de somnolencia siempre activa, nueva interfaz del comma four, código movido a `openpilot/`, AGNOS 20.8.

### opendbc (rama `opendbc-nap-v1.0` de este repositorio)

El opendbc de NotAutopilot portado al opendbc que usa openpilot 1.0 (`66b40028`):

- **Seguridad del panda `SAFETY_TESLA_PREAP`** reescrita para la nueva arquitectura de opendbc 1.0, que ejecuta cada comprobación dos veces sobre dos copias del estado y las compara. Mantiene todas las comprobaciones de NAP: límites de ángulo y de velocidad del volante, desactivación por mano en el volante (nivel ≥ 3) y por errores 6–9 de la EPAS, puerta abierta, salir de D, cancelación por palanca con filtro de eco de 600 ms, sin AEB, y pedal solo con el permiso del modo pedal.
- Nuevo identificador de modo: **39** (antes 37). Los flags pasan a ser 1 = pedal, 2 = emulación del radar, 4 = radar tras el morro.
- **Emulación del gateway para el radar Bosch** fuera de las copias redundantes, una sola vez por trama CAN. Su salida es idéntica byte a byte a la de NAP (comprobado con 20.000 tramas).
- **Encendido por CAN** (GTW_status 0x348) movido del fork del panda a `opendbc/safety/ignition.h`, donde lo tiene ahora upstream.
- Plataforma `TESLA_MODEL_S_PREAP` sin el peso del coche (upstream eliminó la masa del modelo del vehículo). El *slip factor* de seguridad se ha recalculado para que coincida con Python.
- Ajuste longitudinal del pedal adaptado: openpilot 1.0 solo admite término integral más *feedforward*, que equivale exactamente al ajuste de NAP (kp = 0, kf = 1, ki bajo).
- Eliminada la dependencia `crcmod` (no existe en openpilot 1.0): CRC-8 propio, verificado contra crcmod.
- Parámetro nuevo `NAPAutospeed`.
- Tests de seguridad del Pre-AP adaptados al nuevo framework de tests.

### openpilot

- `car_events.py` (antes `car_specific.py`): alertas del crucero de Tesla y de "pedal no calibrado". El crucero por software del pedal usa el camino de activación PCM.
- `card.py`: en modo pedal, la velocidad objetivo la fija el carstate del Pre-AP.
- `selfdrived.py`: alertas de crucero por pedal y de regeneración máxima. El freno deja la dirección activa y quita solo la velocidad. Ajustada la comprobación de "cruise mismatch".
- Planificador longitudinal: distancia de seguimiento NAP 1–7, límite de aceleración adaptativo cerca del coche de delante, y Autospeed opcional para el pedal.
- `radard.py`: el radar Bosch emite a 8 Hz. Solo para el Pre-AP, el filtro de Kalman usa dt = 1/8 s, cada medida se filtra una sola vez y la frecuencia de `radarTracks` no invalida el estado del radar.
- Interfaz: panel NAP en el comma 3X y en el comma four (adaptado a las nuevas librerías gráficas de openpilot 1.0). Verde durante la anulación si la dirección sigue activa (solo en el Pre-AP).
- `manager.py`: con un script NAP en marcha (calibrar el pedal, flashear la EPAS…) se paran los procesos que usan el panda.
- `launch_chffrplus.sh`: bloqueo del comma 3.
- `log.capnp` y `params_keys.h`: eventos y parámetros NAP (identificadores reubicados para no chocar con los nuevos de openpilot 1.0).
- Scripts de `scripts/nap/` adaptados (imports de `openpilot.cereal`, identificadores de seguridad nuevos en `diagnose_radar.py`).

### Lo que se ha quitado

- **Fork del panda**: ya no hace falta. El encendido por CAN está en opendbc y el soporte de pandas antiguos (F4, white/black) no aplica al comma 3X/four.
- **Plataformas xnor-tech HW1/HW2/HW3** (Model S/X con Autopilot 1, 2 y 3): un Model S 2012 pre-AP no es HW1 (HW1, el Autopilot 1 de Mobileye, llegó a finales de 2014), y el código del Pre-AP no depende de ellas. Además, HW2/HW3 necesitaban un segundo panda externo, que openpilot ha eliminado. Se pueden portar más adelante si hiciera falta.
- Cambios de CI de NotAutopilot y el logo del spinner.

## Submódulos

| Submódulo | Commit | Origen |
|---|---|---|
| `opendbc_repo` | rama `opendbc-nap-v1.0` | este repositorio: opendbc de openpilot 1.0 (`66b40028`) + NAP |
| `panda` | `2ac5253d` | commaai/panda, el de openpilot 1.0 (= último de upstream) |
| `msgq_repo` | `42554d0a` | commaai/msgq, el de openpilot 1.0 |
| `rednose_repo` | `b0113ffe` | commaai/rednose, el de openpilot 1.0 (= último de upstream) |
| `teleoprtc_repo` | `f19ceb45` | commaai/teleoprtc, el de openpilot 1.0 (= último de upstream) |
| `tinygrad_repo` | `9ae5c0bd` | tinygrad, el de openpilot 1.0 |

Se usan exactamente los commits con los que comma publicó openpilot 1.0, que también son los que usa hoy `master`. Lo que hay después en upstream no afecta al Tesla: en opendbc son 15 commits de Toyota, Hyundai, Rivian, Chrysler, firmwares y herramientas, y en msgq una actualización de herramientas. Cambiar tinygrad rompería la compilación de los modelos.

## Pruebas realizadas

- Tests de seguridad de opendbc (incluidos los del Pre-AP con y sin pedal) y análisis MISRA del código de seguridad: OK.
- **Firmware del panda (STM32H7) compilado** con `-Werror` y la seguridad del Pre-AP incluida. El MISRA del panda solo muestra un aviso que ya existe en upstream.
- Simulación del proceso `card` de openpilot con CAN sintético del Pre-AP, con y sin pedal: se identifica el coche, se activa con la palanca y el 100 % de los mensajes enviados los acepta la seguridad del panda.
- Tests de openpilot de eventos, planificador, radard y alertas, más tests nuevos del Pre-AP.
- Panel NAP dibujado sin errores en el comma 3X y en el comma four.

## Plan de pruebas

1. **Instalación**: que actualice AGNOS, compile y arranque. En *Ajustes → NAP*, que *Force Pre-AP* esté activado.
2. **Solo volante, sin pedal**, en una zona tranquila: un tirón de la palanca, mantenimiento de carril, desactivar con la mano y empujando la palanca.
3. **Crucero de Tesla** (sin pedal): doble tirón, activación y cancelación del crucero original desde openpilot, y el freno.
4. **Con pedal**: calibrar, comprobar el ACC con Autospeed desactivado y, solo después, probar Autospeed.
5. **Radar** (si lo tienes): emulación, *Test Radar*, y seguimiento del coche de delante.

Si algo falla, guarda la ruta en comma connect o el mensaje de error.

## Créditos

- **NotAutopilot** y sus testers: el port pre-AP original.
- **[Boggyver](https://github.com/boggyver) y el proyecto [Tinkla](https://tinkla.us/t/index)**: los primeros en demostrar openpilot en un Tesla pre-AP.
- **[Lukas Loetkolben](https://github.com/lukasloetkolben)** y **[xnor-tech](https://github.com/xnor-tech)**: soporte Tesla y modelo de seguridad aislado.
- **[comma.ai](https://comma.ai)**: openpilot.

## Datos del usuario

Por defecto, openpilot sube los datos de conducción a los servidores de comma. Puedes verlos en [comma connect](https://connect.comma.ai/) y desactivar la subida en los ajustes.

## Licencia

Publicado bajo la [licencia MIT](LICENSE). Incluye código derivado de [openpilot de comma.ai](https://github.com/commaai/openpilot), de [NotAutopilot](https://github.com/NotAutopilot/openpilot) y del [proyecto Tinkla](https://github.com/boggyver/openpilot), todos bajo licencia MIT.

> **THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
> YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
> NO WARRANTY EXPRESSED OR IMPLIED.**

Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys' fees and costs) which arise out of, relate to or result from any use of this software by user.

Any user of this software shall also indemnify and hold harmless the NotAutopilot project, its contributors, maintainers, and affiliates from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys' fees and costs) which arise out of, relate to or result from any use of this software by user.
