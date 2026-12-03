# Control de lazo cerrado para la climatización de una sala de servidores

Trabajo Final Integrador de **Teoría de Control**, UTN FRBA, comisión **K4572**, 2do cuatrimestre 2026.
Autor: **Santino Bouvet**. Profesor: Omar Oscar Civale.

Este repositorio contiene el programa que simula y verifica el sistema de control descripto en la memoria técnica. El sistema regula la temperatura del pasillo frío de una sala de 20 racks (160 kW), refrigerada por unidades CRAH de agua helada (3 × 90 kW + 1 en reserva N+1). Lo hace mediante un controlador PI de acción inversa con anti-windup.

## Recursos necesarios

| Recurso | Detalle |
|---|---|
| Sistema operativo | Windows, Linux o macOS |
| Python | 3.9 o superior ([python.org/downloads](https://www.python.org/downloads/)) |
| Bibliotecas | NumPy y Matplotlib (ver `requirements.txt`) |
| Hardware | Cualquier PC actual. El ensayo completo tarda unos segundos. |
| Modos tiempo real e interactivo | Requieren entorno gráfico (Tkinter, incluido en el instalador oficial de Python) |

## Acceso e instalación

1. Descargar el repositorio. Hay dos formas:
   - Desde la web: botón verde **Code → Download ZIP**, y descomprimir.
   - Con Git: `git clone https://github.com/Santibouvet/TRABAJO-FINAL-INTEGRADOR.git`
2. Abrir una terminal en la carpeta del repositorio e instalar las dependencias:

   ```
   python -m pip install -r requirements.txt
   ```

## Ejecución

| Comando | Qué hace |
|---|---|
| `python simulacion_crah.py` | Ejecuta el ensayo completo de 4 horas. Imprime los parámetros del lazo, extractos del tablero de control, las métricas de desempeño y dos ensayos de sensibilidad: el aporte del anti-windup y el pico de temperatura según cuánto tarde en entrar la unidad de reserva N+1. Genera `tablero_control.log` y los gráficos `g1` a `g5`. |
| `python simulacion_crah.py --tiempo-real` | Reproduce el ensayo en tiempo acelerado. Los gráficos de temperatura, señal de control y balance térmico se actualizan en vivo, y el tablero se imprime en la consola en cada ciclo de scan (cada 30 s simulados). |
| `python simulacion_crah.py --tiempo-real --velocidad 60` | Igual que el anterior, pero con 60 s simulados por cada segundo real. Por defecto son 120, de modo que el ensayo dura 2 minutos. |
| `python simulacion_crah.py --interactivo` | Simulación en línea, descripta en la sección siguiente. |
| `python simulacion_crah.py --interactivo --kp 5 --ki 0.01` | Igual que el anterior, con valores iniciales elegidos. También acepta `--k`, `--consigna`, `--velocidad` y `--sin-escenario`. |
| `python diagrama_bloques.py` | Regenera el diagrama de bloques `g0_diagrama_bloques.png`. |

En Linux y macOS puede ser necesario usar `python3` en lugar de `python`.

## Simulación interactiva

Con `--interactivo` la simulación se calcula en línea, paso a paso, y puede parametrizarse mientras corre:

- **Iniciar / Pausar / Continuar**: un mismo botón arranca la simulación, la detiene y la retoma desde donde quedó.
- **Reiniciar**: vuelve a t = 0 con los parámetros elegidos en ese momento.
- **Deslizadores**: Kp, Ki, ganancia de la planta K (a través de la capacidad instalada, K = Qmax / (100 · UA)), consigna y velocidad. Los cambios se aplican en el instante.
- **Perturbaciones**: botones para disparar en el instante actual una ola de calor, el alta de un rack, la apertura de la puerta o la falla de una unidad CRAH.
- **Duraciones**: dos deslizadores fijan cuánto dura la apertura de puerta y cuánto tarda en entrar la unidad de reserva N+1. Con ellos se puede llevar una perturbación más allá de su tiempo tolerable y ver cómo pasa a ser una falla.
- **Escenario del informe**: si está marcado, al reiniciar se programan las cuatro perturbaciones del ensayo de la memoria técnica.

La ventana tiene tres gráficos, que comparten el eje de tiempo:

1. **Variable controlada**: temperatura del pasillo frío θo(t), con la consigna, la banda de normalidad de ±1 °C y el límite ASHRAE de 27 °C.
2. **Variable manipulada**: señal de control u(t), en % de la capacidad frigorífica. En 100 % el actuador está saturado.
3. **Balance térmico**: el calor que disipan los racks frente al calor que extraen los CRAH, junto con la capacidad disponible.

Por defecto avanza 300 s simulados por cada segundo real, de modo que el ensayo de 4 h dura unos 48 s. Al completar las 4 h la simulación se pausa sola; con **Continuar** sigue otro tramo de 4 h.

El panel de la ventana muestra la temperatura, el error, la señal de control y la zona de operación, junto con el amortiguamiento y la constante de tiempo dominante del lazo cerrado que resultan de los parámetros actuales. Para la puerta y la unidad CRAH fuera de servicio indica el tiempo transcurrido frente al tiempo tolerable y si se comporta como perturbación o como falla; para la ola de calor y el alta de rack, la reserva de capacidad que queda. El tablero de control se imprime en la consola en cada ciclo de scan.

## Contenido

| Archivo | Descripción |
|---|---|
| `simulacion_crah.py` | Simulación del lazo completo: planta térmica, cadena de medición (PT100, transmisor 4-20 mA, shunt de 250 Ω y conversor A/D de 10 bits), controlador PI con anti-windup, actuador y perturbaciones. |
| `diagrama_bloques.py` | Genera el diagrama de bloques del sistema. |
| `tablero_control.log` | Tablero de control completo: una línea por ciclo de scan con temperatura, tensión medida, error, señal de control, potencias y zona de operación. |
| `g0_diagrama_bloques.png` | Diagrama de bloques del lazo. |
| `g1_temperatura.png` | Variable controlada: temperatura del pasillo frío. |
| `g2_senal_control.png` | Variable manipulada: señal de control u(t). |
| `g3_carga.png` | Calor disipado por la carga, potencia frigorífica entregada y capacidad disponible. |
| `g4_error.png` | Señal de error e(t). |
| `g5_comparacion_p_pi.png` | Comparación entre control proporcional puro y proporcional-integral. |

## Escenario simulado

La sala arranca a 26,5 °C con consigna de 22 °C. Durante el ensayo se introducen cuatro perturbaciones:

| Minuto | Perturbación | Tipo |
|---|---|---|
| 45 | Ola de calor: +13 °C en el entorno de la sala (25 → 38 °C) y −12 % de capacidad frigorífica | Externa, rampa |
| 100 | Alta de un rack nuevo: +15 kW | Interna, escalón permanente |
| 150 | Apertura de puerta: +25 kW durante 90 s | Externa, impulso |
| 190 | Falla de una unidad CRAH durante 4 min, hasta que arranca la de reserva | Interna, escalón temporal |

Resultados principales:

| Indicador | Control PI | Control P |
|---|---|---|
| Error medio en régimen permanente (min 133-148) | +0,02 °C | −5,66 °C |
| Tiempo fuera del rango ASHRAE (18-27 °C) | 0 % | 55 % |
| Temperatura máxima durante las perturbaciones | 26,3 °C | 31,8 °C |

Tiempo tolerable de cada perturbación. Mientras no lo supera, el lazo la compensa y el sistema sigue operando con normalidad; si se prolonga más allá de ese tiempo, pasa a ser una falla. En el ensayo, las cuatro son perturbaciones.

| Perturbación | Tiempo tolerable | En el ensayo | Pico |
|---|---|---|---|
| Ola de calor | Sin límite mientras haya reserva de capacidad (con ola y rack, u ≈ 87 %) | Permanente | 24,8 °C |
| Alta de rack | Sin límite mientras haya reserva de capacidad | Permanente | 22,9 °C |
| Apertura de puerta | Unos 110 s: hasta ahí no sale de la banda de ±1 °C. Desde unos 8 min el actuador satura | 90 s | 22,8 °C |
| Unidad CRAH fuera de servicio | 280 s: hasta ahí no se superan los 27 °C de ASHRAE | 240 s | 26,3 °C |

Si la unidad N+1 tardara 5 min en entrar, la sala llegaría a 27,3 °C y estaría 36 s fuera del rango ASHRAE: la perturbación pasaría a ser una falla. El programa calcula los dos tiempos tolerables y avisa si no coinciden con las constantes `T_TOL_PUERTA` y `T_TOL_CRAH`.

## Modificar el ensayo

Todos los parámetros están declarados como constantes al comienzo de `simulacion_crah.py`: consigna, capacidad instalada, sintonía del controlador por asignación de polos (`TAU_DOM` y `ZETA`, de los que se calculan `KP` y `TI`) y tiempo de scan `TS`, cadena de medición y umbrales. Los instantes de las perturbaciones la duración de la apertura de puerta (`D_PUERTA`), el tiempo de entrada de la reserva (`T_CONMUTACION_N1`) y los tiempos tolerables (`T_TOL_PUERTA`, `T_TOL_CRAH`) están en la sección 2 del archivo. La función `simular()` acepta `con_integral=False` (control proporcional puro con polarización fija), `anti_windup=False`, `t_conmutacion_n1=<segundos>` y `d_puerta=<segundos>`.
