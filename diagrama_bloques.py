"""Diagrama de bloques del sistema de control termico de la sala de servidores."""

import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch, Rectangle

# Misma tipografia que el informe (Calibri) si esta instalada.
if any(f.name == "Calibri" for f in font_manager.fontManager.ttflist):
    plt.rcParams["font.family"] = "Calibri"

TINTA = "#1c1c1a"
GRIS = "#52514e"
GRAFITO = "#3b3b3b"       # controlador y titulos
GRIS_OSCURO = "#5f5f5f"   # actuador y planta
GRIS_MEDIO = "#8c8c8c"    # rama de medicion
OCRE = "#b07d2b"          # entradas externas: perturbaciones y carga (unico acento)
FONDO_CTRL = "#efefef"
FONDO_PROC = "#f5f5f5"
FONDO_MED = "#f5f5f5"
E = 1.2                   # factor de escala de las letras (legibilidad al imprimir)

fig, ax = plt.subplots(figsize=(13.4, 6.4), dpi=220)
ax.set_xlim(0, 147)
ax.set_ylim(-3, 70)
ax.axis("off")


def bloque(x, y, w, h, texto, sub="", fondo="white", borde=GRIS_OSCURO, fs=8.6 * E):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.2",
                                linewidth=1.4, edgecolor=borde, facecolor=fondo, zorder=3))
    if sub:
        ax.text(x + w / 2, y + h - 2.6, texto, ha="center", va="center",
                fontsize=fs, color=TINTA, zorder=4, weight="bold")
        ax.text(x + w / 2, y + (h - 4.4) / 2 + 0.3, sub, ha="center", va="center",
                fontsize=fs - 1.4 * E, color=GRIS, zorder=4, linespacing=1.25)
    else:
        ax.text(x + w / 2, y + h / 2, texto, ha="center", va="center",
                fontsize=fs, color=TINTA, zorder=4, weight="bold")


def suma(x, y, signos, r=2.4):
    """signos: lista de (signo, dx, dy) con la posicion relativa de cada signo."""
    ax.add_patch(Circle((x, y), r, linewidth=1.4, edgecolor=TINTA, facecolor="white", zorder=4))
    ax.plot([x - r * 0.62, x + r * 0.62], [y, y], color=TINTA, lw=1.0, zorder=5)
    ax.plot([x, x], [y - r * 0.62, y + r * 0.62], color=TINTA, lw=1.0, zorder=5)
    for signo, dx, dy in signos:
        ax.text(x + dx * r * 1.55, y + dy * r * 1.35, signo, ha="center", va="center",
                fontsize=10 * E, color=TINTA, zorder=5)


def flecha(p0, p1, etiqueta="", et_dy=1.9, et_dx=0.0, fs=7.8 * E, ha="center"):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle="-|>", mutation_scale=12,
                                 linewidth=1.3, color=TINTA, zorder=2, shrinkA=0, shrinkB=0))
    if etiqueta:
        mx, my = (p0[0] + p1[0]) / 2 + et_dx, (p0[1] + p1[1]) / 2 + et_dy
        ax.text(mx, my, etiqueta, ha=ha, va="center", fontsize=fs, color=GRIS, zorder=5)


def linea(p0, p1):
    ax.plot([p0[0], p1[0]], [p0[1], p1[1]], color=TINTA, lw=1.3, zorder=2)


def grupo(x, y, w, h, titulo, borde, fondo, color_titulo, dx_titulo=1.5):
    ax.add_patch(Rectangle((x, y), w, h, linewidth=1.1, edgecolor=borde, facecolor=fondo,
                           zorder=0, ls=(0, (5, 3))))
    ax.text(x + dx_titulo, y + h - 1.8, titulo, ha="left", va="center", fontsize=8.2 * E,
            color=color_titulo, weight="bold", zorder=1)


y = 40.0          # eje del lazo directo
yf = 9.0          # eje de la realimentacion

# ---------------------------------------------------------------- agrupadores
grupo(10, 29, 51, 25.5, "CONTROLADOR (BMS / PLC) — dominio digital", GRAFITO, FONDO_CTRL, GRAFITO)
grupo(63, 29, 57, 25.5, "ACTUADOR + PLANTA", GRIS_OSCURO, FONDO_PROC, GRAFITO)
grupo(2.5, 1.5, 108, 17, "RAMA DE REALIMENTACIÓN Y MEDICIÓN (H total = 133,3 mV/°C)",
      GRIS_MEDIO, FONDO_MED, GRIS_OSCURO, dx_titulo=20.0)

# ---------------------------------------------------------------- lazo directo
ax.text(0.5, y - 5.0, "R = 22 °C", ha="left", va="center", fontsize=8.6 * E,
        color=TINTA, weight="bold")
ax.text(0.5, y - 8.6, "consigna\nen el BMS", ha="left", va="center", fontsize=7.4 * E, color=GRIS)
flecha((0.5, y), (12.8, y), etiqueta="θi", et_dx=-2.4)

suma(15.2, y, signos=(("+", -1, 1), ("−", -1, -1)))
ax.text(15.2, y + 5.6, "comparador\ndigital", ha="center", va="center", fontsize=7.0 * E,
        color=GRIS, style="italic")
flecha((17.6, y), (21.0, y), etiqueta="e(kT)", fs=7.2 * E)

bloque(21.0, y - 7.0, 18.5, 14.0, "Controlador PI",
       "Amplifica el error (Kp)\nKp = 3,70 %/°C\nTi = 500 s · Ts = 30 s\ncon anti-windup",
       borde=GRAFITO)
ax.text(30.25, y + 10.2, "1 °C = 133 mV = 27,3 cuentas", ha="center", va="center",
        fontsize=7.0 * E, color=GRIS, style="italic")

flecha((39.5, y), (43.5, y), etiqueta="u(kT)", fs=7.2 * E)
bloque(43.5, y - 5.5, 16.0, 11.0, "Salida analógica", "PWM + filtro\nu → 0-10 V",
       borde=GRAFITO, fs=8.0 * E)
flecha((59.5, y), (66.0, y))
ax.text(62.75, y + 2.2, "0-10 V", ha="center", va="center", fontsize=7.4 * E, color=GRIS,
        zorder=6, bbox=dict(facecolor="white", edgecolor="none", pad=1.2))

bloque(66.0, y - 7.0, 17.0, 14.0, "Actuador",
       "Ventiladores EC\n+ válvula de 3 vías\n(agua helada)", borde=GRIS_OSCURO)
flecha((83.0, y), (88.6, y), etiqueta="Qcool")
ax.text(85.8, y - 2.5, "[kW]", ha="center", va="center", fontsize=7.0 * E, color=GRIS)

suma(91.0, y, signos=(("−", -1, 1), ("+", 1, 1)))

bloque(73.5, y + 16.0, 35.0, 10.5, "PERTURBACIONES  Qd",
       "Ola de calor · Puerta abierta\nAlta de rack · Falla de CRAH", borde=OCRE, fs=8.2 * E)
flecha((91.0, y + 16.0), (91.0, y + 2.4), etiqueta="[kW]", et_dx=1.2, et_dy=-1.5,
       fs=7.0 * E, ha="left")

# La carga (los racks) no entra al punto suma como una perturbacion: es la
# receptora de la respuesta. Su calor (Q_IT) forma parte del balance de la planta.
flecha((93.4, y), (97.0, y))
bloque(97.0, y - 7.0, 21.0, 14.0, "PLANTA — Sala",
       "ΣQ = Q_IT + Qd − Qcool\nθo = ΣQ / (C·s + UA)\nτ = 1200 s", borde=GRIS_OSCURO)

# salida: la temperatura del pasillo frio llega a la carga
flecha((118.0, y), (128.0, y), etiqueta="θo(t)")
ax.text(123.0, y - 2.6, "[°C]", ha="center", va="center", fontsize=7.0 * E, color=GRIS)
bloque(128.0, y - 7.0, 18.0, 14.0, "CARGA",
       "20 racks × 8 kW\n= 160 kW\nreciben el aire\na la temperatura θo", borde=OCRE, fs=8.2 * E)

# ---------------------------------------------------------------- realimentacion
linea((123.0, y), (123.0, yf))
ax.add_patch(Circle((123.0, y), 0.8, color=TINTA, zorder=5))
flecha((123.0, yf), (103.5, yf))

bloque(85.0, yf - 5.0, 18.5, 10.0, "Sensor PT100", "Clase A · 3/4 hilos\n0,385 Ω/°C",
       borde=GRIS_MEDIO)
flecha((85.0, yf), (71.0, yf), etiqueta="R [Ω]")
bloque(52.0, yf - 5.0, 19.0, 10.0, "Transmisor", "Span 10–40 °C\n4–20 mA", borde=GRIS_MEDIO)
flecha((52.0, yf), (43.0, yf), etiqueta="4–20 mA")
bloque(25.5, yf - 5.0, 17.5, 10.0, "Shunt 250 Ω", "1 V ↔ 10 °C\n5 V ↔ 40 °C", borde=GRIS_MEDIO)
flecha((25.5, yf), (21.5, yf), etiqueta="1–5 V", fs=7.0 * E)
bloque(5.5, yf - 5.0, 16.0, 10.0, "ADC 10 bits", "4,89 mV/LSB\n0,0367 °C/LSB", borde=GRAFITO)
flecha((15.2, yf + 5.0), (15.2, y - 2.4), etiqueta="f(kT)", et_dx=1.2, et_dy=-3.0, ha="left")

# leyenda de dominios
ax.text(2.5, -1.6, "Señales analógicas: resistencia, corriente y tensión en la rama de medición; "
        "0-10 V hacia el actuador.  Señales digitales: dentro del controlador (muestreo cada 30 s).",
        ha="left", va="center", fontsize=7.2 * E, color=GRIS, style="italic")

fig.tight_layout()
fig.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), "g0_diagrama_bloques.png"),
            bbox_inches="tight", facecolor="white")
print("OK")
