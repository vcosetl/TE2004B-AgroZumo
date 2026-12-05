# ZumitoConFritos V6 — LEEME

## Qué cambió (organización)
| Módulo | Contenido |
|---|---|
| `ZumitoConFritos.c` | main, objetos RTOS, tabla `TASKS[]`, almacén de pose con mutex |
| `io_tasks.c` | BusTask (CAN, botones, GP25 — único dueño de SPI0/GP0/GP25), Hmi, Logger, USB, buzzer, operaciones |
| `imu.c` | ImuTask (dueño de I2C0) y utilidades de giroscopio |
| `trip.c` | modelo de rumbo, constructor de rutas, `align_to`, `run_trip` |
| `mission1.c` | ruta de la misión 1 (`mission1_build`) |
| `mission2.c` | misión 2 (lógica de V5.1, sin cambios funcionales) |
| `mission_task.c` | MissionTask en etapas: arranque → espera → preparar → ejecutar → terminar / recuperar |
| `rf_profiles.h` | perfiles del seguidor de ruta: 0 base, 1 preciso (GA), 2 rápido (GA) |

Prioridades (núcleo 0 = E/S, núcleo 1 = control): Bus 4, Mission 3 (sola en núcleo 1), Imu 3, Hmi 2, Logger 1, Usb 1.

## Defectos corregidos (candidatos a causar el fallo de M1)
1. El origen de cada misión se tomaba de la variable `g_barn`, que quedaba obsoleta (p. ej. tras M2, que termina en la esquina blanca). Ahora se lee de la cámara en cada misión.
2. Estado que se filtraba de una misión a otra (sentido de giro aprendido, calibración de M2, temporizador de cámara perdida, banderas de LED/melodía, ruta). `mission_context_reset()` lo limpia al iniciar cada misión.
3. Lecturas de pose entre núcleos sin protección (un `double` son dos accesos de 32 bits en el RP2040). Ahora hay instantáneas con `poseMutex`.
4. Prioridades y propiedad de pines (GP0/GP25) ordenadas; código muerto eliminado.

## Defecto adicional encontrado en la segunda ronda
`align_to()` (alineación inicial antes de la primera recta) tenía un límite de 20 s y pulsos fijos de 1500: si el robot arrancaba mirando ~190° al lado opuesto, no alcanzaba y la misión terminaba en ERROR sin moverse (M1 desde la esquina blanca y M1 repetida). Ahora, con error mayor a 45° usa pulsos más fuertes (hasta 2700 / 350 ms) y el límite es de 40 s (`ALIGN_*` en `mission_config.h`).

## Perfiles del seguidor de ruta (`mission_config.h`)
`RF_PROFILE_M1` y `RF_PROFILE_M2` (0, 1 o 2). Por defecto 0 (constantes de V5.1).
0 = base, 1 = preciso (GA), 2 = rápido (GA). Orden de pruebas recomendado en el robot: M1 con 0, luego M1 con 1; M2 se queda en 0 hasta verificar M1.
Los perfiles 1 y 2 suben `v_cruise` de 2784 a ~3890 y bajan `latency_ms` de 175 a ~105: están en el límite de la región de búsqueda (±40 %). Si el robot oscila o se pasa de los puntos, vuelve a 0.

## Evidencia de simulación
Entrenamiento: 250 generaciones, población 96, 40 plantas por evaluación con amplitud 0.4–2.5, costo = media + 0.5·media de las 6 peores plantas (8 corridas, 4 semillas por misión/modo).
Validación del algoritmo en plantas no vistas (3000 por celda, perfil preciso): 0 fallas en amplitud 1.0 y 1.5; M2 0 en 2.0; M1 1 en 2.0. Con el perfil base de V5.1: 7 % de fallas en amplitud 1.0.
Validación del firmware completo (firmware real compilado contra el simulador, sin ninguna falla):
| Caso | Corridas | Fallas |
|---|---|---|
| M1, perfil 1, amplitud 1.0 / 1.5 / 2.0 | 60 / 60 / 60 | 0 |
| M2, perfil 1, amplitud 1.0 / 2.0 | 50 / 50 | 0 |
| M1 y M2, perfil 2, amplitud 1.5 | 40 / 40 | 0 |
| M2→M1 (barn 1, barn 2, esquina blanca), M1→M2, M1→M1, perfil 1, amplitud 1.0 y 2.0 | 12 por celda (120) | 0 |
| M1 y M2, perfil 0, amplitud 0.5 | 20 / 20 | 0 |
Detalle en `simulador_y_genetico/full_val.out`. La amplitud 1.0 equivale a ±20 % en la ganancia de motores, ±25 % zona muerta, ±25 % latencia de cámara, etc.; arriba de 2.0 el modelo da parámetros sin sentido físico y no se usó.

## Limitaciones
- La planta (zona muerta, retardo de motor, latencia de cámara, giroscopio) es un modelo supuesto, no identificado en tu robot. "Cero fallas" significa cero fallas dentro de ese modelo, no una garantía en hardware.
- El simulador usa hilos y un reloj acelerado: las corridas en que el anfitrión se congeló más de 100 ms se detectan (`SIMSTALL`) y se repiten con reloj lento; no cuentan como fallas del firmware.
- No pude compilar con el Pico SDK real; las llamadas al SDK se mantuvieron iguales a las de tu V5.1. Compila con CMake/extensión de Pico y reporta cualquier error.
- No reproduje un fallo real de M1: la causa en el robot no está confirmada.
- El código del algoritmo genético anterior no estaba disponible; escribí uno equivalente (torneo, cruce BLX-0.3, mutación, elitismo, región de confianza). Está en `simulador_y_genetico/`.
