# MOSAC Quadruped

Robot cuadrúpedo de 12 grados de libertad, impreso en 3D y movido por servos DS3235 (35 kg·cm, 270°), que aprende a
caminar con **MOSAC** (*Multi-Objective Soft Actor-Critic*), un algoritmo de aprendizaje por refuerzo profundo.
Proyecto Final R6051 (2024) de la UTN – Facultad Regional Buenos Aires; el diseño, los ensayos y los resultados están en el
[informe final](docs/Informe_Proyecto_Final.pdf). Después del informe se agregaron caminatas programadas en Webots
(adelante, atrás y giro en el lugar), una página de teleoperación y firmwares de prueba seguros para el robot real.

![El robot caminando en Webots](docs/media/webots_showcase_2026-12-01/pictures/gait_v2_forward_2.png)

## Estructura del repositorio

```
MOSAC_Quadruped/
├── 3d_model/            mecánica: piezas y ensambles de SolidWorks, STL para imprimir
├── docs/                informe final, fotos y videos, registros de laboratorio
├── firmware/            código de los microcontroladores del robot
│   ├── quadruped_control_mcu/       firmware principal de la NUCLEO-F412ZG (y el HAL/CMSIS que usan los demás)
│   ├── gait_runner/                 la caminata de Webots portada a C, con capas de seguridad
│   ├── leg_lab/                     pruebas de una pata: monitor, chequeo, calibración de potenciómetros, límites
│   ├── servo_test_leg/              primer firmware de prueba de servos (reemplazado por leg_lab)
│   ├── programmed_gait/             caminata programada original, proyecto Keil µVision (legado)
│   └── imu/                         sketch Arduino de la IMU (XIAO nRF52840 Sense, filtro de Kalman)
├── rl/                  el agente MOSAC: entrenarlo, compararlo y ejecutarlo en el robot
│   ├── soft_actor_critic_pytorch/   entrenamiento contra el simulador
│   ├── test_benches/                pruebas en entornos MuJoCo multiobjetivo y comparación con otros algoritmos
│   └── quadruped_control_rpi/       ejecución de la política en la Raspberry Pi 4
├── simulation/          simuladores
│   ├── webots/                      simulador actual: mundos, controladores y modelo del robot
│   └── coppelia/                    primer simulador (CoppeliaSim), con un modelo simplificado (legado)
└── teleoperation/       página web y servidor para manejar el robot de Webots con video en vivo
```

Cada carpeta con un `README.md` propio tiene allí el detalle de uso: `firmware/gait_runner`, `firmware/leg_lab`,
`firmware/servo_test_leg`, `simulation/webots/controllers/programmed_yaw` y `teleoperation`.

## Cómo se conectan las partes

```
Robot real
  Raspberry Pi 4 ─ rl/quadruped_control_rpi: arma el estado y ejecuta la política MOSAC (PyTorch)
     │ SPI: acciones ⇄ 12 ángulos medidos              ▲ I2C: pitch, roll y sus velocidades
     ▼                                                  │
  NUCLEO-F412ZG ─ firmware/quadruped_control_mcu       XIAO nRF52840 Sense ─ firmware/imu
     │ PWM (TIM2/3/4)       ▲ ADC: potenciómetro interno de cada servo, filtrado y calibrado
     ▼                      │
  12 servos DS3235: por pata, body (hombro), fémur y tibia

Entrenamiento
  rl/soft_actor_critic_pytorch/main_sac.py ⇄ TCP 127.0.0.1:57175 ⇄ Webots, controlador mosac_controller
                                                                  (antes CoppeliaSim, scripts/MainScript.lua)
Caminatas programadas (sin IA)
  programmed_gait → programmed_gait_v2 → programmed_yaw   (controladores de Webots)
                                              ├── portada a C ─▶ firmware/gait_runner
                                              └── --teleop ⇄ UDP/TCP ⇄ teleoperation/server.py ⇄ WebRTC ⇄ navegador
```

Las articulaciones se nombran igual en todo el repositorio: `B`ody / `F`émur / `T`ibia seguido de la pata `FR`, `FL`,
`BR` o `BL` (por ejemplo `TBL` es la tibia trasera izquierda).

## Qué hay en cada directorio

### `firmware/`: NUCLEO-F412ZG (STM32F412) y XIAO

| Proyecto | Qué es | Compilación | Estado |
|---|---|---|---|
| `quadruped_control_mcu/` | Firmware del robot con la política: esclavo SPI de la Raspberry Pi, lectura de los 12 potenciómetros por ADC+DMA con filtro de mediana, tablas de calibración (`Core/Inc/calibration_ADC.h`), control PI de los servos y máquinas de estado | `make` (STM32CubeMX + `arm-none-eabi-gcc`); `commands` tiene OpenOCD/GDB | El usado en el informe |
| `gait_runner/` | Caminata hacia adelante de `programmed_yaw` en C, con chequeo en seco, ventanas por articulación y vigilancia eléctrica | `./build.sh` (Docker) o `make`; `make test` la compara con la versión Python | No probado en el robot |
| `leg_lab/` | Pruebas de a una pata: `MONITOR`, `CHECK`, `POTCAL`, `LIMITS`; `tools/leg_lab_log.py` registra y resume la salida serie | `make` | No probado en el robot |
| `servo_test_leg/` | Primera prueba de servos, lenta y a lazo abierto; resultados del 2026-11-17 en su README | `make` | Usado en el robot; reemplazado por `leg_lab` |
| `programmed_gait/` | Caminata programada original, sin PID | Keil µVision (`MDK-ARM/`), trae su propia copia de HAL/CMSIS | Legado |
| `imu/` | `Quadruped_IMU.ino`: LSM6DS3 + filtro de Kalman, esclavo I2C (dirección `0x1`) de la Raspberry Pi; capturas de la calibración | Arduino IDE | El usado en el informe |

`gait_runner`, `leg_lab` y `servo_test_leg` toman el HAL, el CMSIS y `calibration_ADC.h` de `../quadruped_control_mcu`, así
que esas carpetas tienen que seguir siendo hermanas. El volcado del firmware original de la placa (`firmware_backup/`, que
usa `make restore`) no está en git.

### `rl/`: el agente MOSAC

| Carpeta | Contenido |
|---|---|
| `soft_actor_critic_pytorch/` | `SAC.py`, `Networks.py`, `ReplayBuffer.py` (el agente multiobjetivo, condicionado por un vector de preferencias), `Environment.py` (estado, recompensas y fin de episodio), `CoppeliaSocket.py` (servidor TCP en el puerto 57175; el nombre viene de CoppeliaSim, hoy se conecta el controlador de Webots), `main_sac.py` (entrenamiento con gráficos en vivo, pyqtgraph) y `TrainHistory.py`. `requirements.txt` no incluye PyTorch |
| `test_benches/` | Una versión de MOSAC sobre `mo-gymnasium` (MuJoCo: `mo-halfcheetah`, `mo-walker2d`), los mismos problemas con CAPQL, PGMORL y GPI-PD de `morl-baselines`, y `3D_Plot_Return.py` (retorno en función de las preferencias) |
| `quadruped_control_rpi/` | `main.py`: ciclo SPI (NUCLEO) → I2C (IMU) → política → SPI en la Raspberry Pi 4 con `pigpio`; `Policy.py`: la red de la política. Los pesos se cargan de `P_net/`, que no está en git |

### `simulation/`

**`webots/`** es un proyecto de Webots (R2023b): `worlds/` (mundos), `controllers/` (un controlador por carpeta),
`protos/` (`URDFMOSACReal.proto` y los URDF exportados de SolidWorks con sus mallas STL) y
`worlds/matrices_de_inercia_y_centros_de_masa_de_links/` (datos de SolidWorks usados en el modelo).
`train_fast.sh` abre un mundo en modo rápido y sin render, para entrenar.

| Controlador | Para qué | Mundos que lo usan |
|---|---|---|
| `mosac_controller` | Entrenar y probar la política: modelo del servo (motor de CC + PID) y cliente TCP de `main_sac.py` | `MOSAC_REAL_V1`, `V3`, `V3_terreno_liso`, `V4`, `V4_terreno_irregular` |
| `prueba_pid` | Validar el modelo del servo contra curvas medidas en el robot (`plot_simVSHw.py`) | `PruebaPID` |
| `programmed_gait` | Caminata programada original: 16 etapas, una pata en el aire, cinemática inversa | ninguno; es la referencia de `test_equivalence.py` |
| `programmed_gait_v2` | La misma caminata parametrizada (`gait_params.json`), con lazo de rumbo y un sintonizador (`tune_gait.py`) | `MOSAC_REAL_V4_gait_v2` |
| `programmed_yaw` | Giro en el lugar, caminar adelante y atrás (`motion_core.py`), modo `--teleop` y cámara | `MOSAC_REAL_V4_yaw`, `MOSAC_REAL_V4_teleop` |
| `simple_controller` | Pone todas las articulaciones en 0 (prueba del modelo) | ninguno |

**`coppelia/`** es el entorno donde se validó MOSAC por primera vez, con un modelo primitivo del robot: `models/` (`.ttm`),
`scenes/` (`.ttt`) y `scripts/` (script principal en Lua que habla con `main_sac.py`, sensores, Kalman, terreno aleatorio y
modelo del servo).

### `teleoperation/`

`server.py` sirve la página y hace de puente WebRTC con el robot de Webots; `web_app_teleoperation/` es la página (React +
Vite + TypeScript, compilada a un solo HTML); `protocol.py` tiene los mensajes que comparte con `programmed_yaw`;
`test_teleop.py` prueba la cadena completa sin Webots.

### `3d_model/`

Piezas y ensambles de SolidWorks; `Cuerpo_completo.SLDASM` es el ensamble del robot. `para_impresion/` tiene los STL a
imprimir (el nombre indica la cantidad y el color, por ejemplo `Femur_Left_v2_x2_plateado.STL`, y `pruebas_shoulders/` las
variantes ensayadas); `para_extremidades_derechas/` e `izquierdas/` las piezas de cada lado; `servo_calibracion/` el banco
con encoder magnético AS5600 para calibrar y caracterizar los servos; `para_soporte/` el soporte de pruebas; `pcbs/` los
modelos 3D de la NUCLEO, la Raspberry Pi 4, el regulador y la placa de interconexión (solo para el ensamble, no los diseños
de las placas); el resto (`rotulas/`, `rulemanes/`, `tornillos/`, `horns_servo/`, `engranajes_servo/`,
`cables_conectores/`) son componentes. `Calibrator_Front/Back` son los calibradores impresos que fijan la pose de
referencia de las articulaciones.

Las carpetas se renombraron a snake_case en diciembre de 2026, y los ensambles guardan las rutas de sus piezas. Si al abrir
un ensamble SolidWorks no encuentra una pieza, se elige *Buscar archivo* y se indica la pieza en la carpeta nueva: con una
vez por carpeta encuentra las demás. Después se guarda el ensamble para que recuerde las rutas nuevas.

### `docs/`

| | |
|---|---|
| `Informe_Proyecto_Final.pdf` | El informe: algoritmo, firmware, PCB, estructura, simulación y resultados |
| `media/webots_showcase_2026-12-01/` | Capturas y videos de las caminatas en Webots (adelante, atrás, giro) |
| `logs/` | Registros de laboratorio: la sesión de trabajo con la NUCLEO de noviembre de 2026 (toolchain, volcado del firmware original, primeras pruebas de servos con `servo_test_leg`) |

## Dependencias entre directorios

Estas rutas relativas están en el código; si se mueve alguna carpeta hay que actualizarlas:

| Quién | Usa | Dónde |
|---|---|---|
| `firmware/gait_runner`, `leg_lab`, `servo_test_leg` | HAL, CMSIS y `calibration_ADC.h` de `firmware/quadruped_control_mcu` | `Makefile` (`DRIVERS`, `CALIB_DIR`) |
| `firmware/gait_runner` | Parámetros y código de `programmed_yaw` y `programmed_gait_v2` | `tools/gen_params.py`, `tools/test_gait.py`, `build.sh` |
| `firmware/leg_lab/tools/leg_lab_log.py` | `gait_core.py` de `programmed_gait_v2` | `GAIT_DIR` |
| `simulation/webots/controllers/programmed_yaw` | `programmed_gait_v2` y `teleoperation/protocol.py` | `sys.path` al inicio de cada módulo |
| `teleoperation` | El mundo `MOSAC_REAL_V4_teleop.wbt` y `programmed_yaw` | `open_webots.sh`, `test_teleop.py` |
| `rl/soft_actor_critic_pytorch` ⇄ `mosac_controller` | Nada en disco: se comunican por TCP en el puerto 57175 | `CoppeliaSocket.py`, `mosac_controller.py` |

## Pruebas sin hardware

```bash
cd simulation/webots/controllers/programmed_yaw && python3 test_turn.py && python3 test_motion.py
```

```bash
cd simulation/webots/controllers/programmed_gait_v2 && python3 test_equivalence.py
```

```bash
cd firmware/gait_runner && make test
```

```bash
python3 firmware/leg_lab/tools/leg_lab_log.py selftest
```

```bash
cd teleoperation && python3 test_teleop.py
```

Necesitan `numpy`; `test_equivalence.py` además `scipy`, y `test_teleop.py` `aiortc`.

## Convenciones

- Nombres de directorios: snake_case en minúsculas (`gait_runner`, `para_impresion`), sin espacios ni tildes, en el idioma
  que ya tienen. Solo conservan su nombre las carpetas que generan las herramientas: `Core/`, `Drivers/` y `MDK-ARM/` de
  STM32CubeMX y Keil, que volverían a aparecer al regenerar el proyecto. Los nombres de archivos no siguen esta regla
  (mundos de Webots, piezas de SolidWorks).
- Código nuevo para la NUCLEO: una carpeta en `firmware/` con su `Makefile`, tomando el HAL de `../quadruped_control_mcu`.
- Controladores de Webots: en `simulation/webots/controllers/<nombre>/<nombre>.py`, como exige Webots.
- `docs/` es solo documentación: informes, imágenes, videos y registros.
- No se versionan los resultados de entrenamiento (`Train/`, `P_net/`, `Resultados*/`), las compilaciones (`build/`) ni
  las corridas del sintonizador (`tuning_runs/`); ver `.gitignore`.
