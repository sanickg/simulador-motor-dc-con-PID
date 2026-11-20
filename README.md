# Simulador de motor DC con controladores intercambiables (PID / PIF)

Proyecto de Teoría de Control en Python. El **motor** y los **controladores** están
completamente desacoplados: cualquier controlador que implemente la interfaz
`Controller` se puede conectar al motor, y agregar uno nuevo toma ~10 líneas.

## Instalación y uso

```bash
pip install -r requirements.txt
python main.py                          # compara PID vs PIF
python main.py --controllers pid pif p  # agrega un controlador P
python main.py --set pid.kp=2 --set pif.ki=10
python main.py --set motor.J=0.002      # cambia parámetros del motor
python main.py --noise 0.5              # ruido en el sensor de velocidad
python main.py --design                 # muestra el diseño analítico de ganancias
python main.py --save resultados        # guarda las figuras (PNG)
python main.py --list                   # controladores disponibles
python examples/custom_controller.py    # ejemplo de controlador propio (ON-OFF)
```

El programa imprime el **análisis teórico** (polos, estabilidad, márgenes de fase y
ganancia), las **métricas** de desempeño y muestra dos figuras: respuesta temporal y
mapa de polos + Bode.

## Estructura

```
main.py                    CLI: simula, analiza y grafica
dcsim/
  motor.py                 Planta: modelo, RK4 y cálculos analíticos (G(s), polos, ganancias)
  simulation.py            Lazo cerrado controlador <-> motor
  analysis.py              Polos de lazo cerrado, márgenes, Tr, Mp, Ts, ess, IAE, ITAE
  design.py                Diseño de ganancias por ubicación de polos
  plots.py                 Gráficas
  controllers/
    base.py                Interfaz Controller + registro (@register)
    p.py  pid.py  pif.py   Controladores
examples/custom_controller.py
```

## Modelo del motor

Ecuaciones eléctrica y mecánica:

$$L\frac{di}{dt} = v - R i - K_e \omega \qquad J\frac{d\omega}{dt} = K_t i - b\omega - T_L$$

Función de transferencia voltaje → velocidad:

$$G(s)=\frac{\omega(s)}{V(s)}=\frac{K_t}{LJ\,s^2+(Lb+RJ)\,s+(Rb+K_tK_e)}$$

Ganancia estática: $G(0)=\dfrac{K_t}{Rb+K_tK_e}$. La perturbación de carga entra por
$G_d(s)=\dfrac{-(Ls+R)}{LJ s^2+(Lb+RJ)s+(Rb+K_tK_e)}$.

Con los parámetros por defecto ($R=1\,\Omega$, $L=10$ mH, $K_e=K_t=0.05$, $J=10^{-3}$,
$b=10^{-3}$) los polos son $\approx -3.6$ y $-97.4$ rad/s: un motor sobreamortiguado con
constante mecánica lenta (~0.29 s) y eléctrica rápida (~10 ms).

Se integra en espacio de estados $\dot{x}=Ax+Bu$, con $x=[i,\omega]^T$ y $u=[v,T_L]^T$,
usando Runge-Kutta 4 y retenedor de orden cero en la entrada.

## Controladores

**PID** (forma paralela, derivada filtrada, derivada sobre la medición, anti-windup por *clamping*):

$$C(s)=K_p+\frac{K_i}{s}+\frac{K_d s}{T_f s+1}$$

**PIF** (PI + feedforward de la referencia): $u = K_{ff}\,r + K_p e + K_i\int e\,dt$, con
$K_{ff}=1/G(0)$. El feedforward está fuera del lazo, así que **no cambia los polos**
(la ecuación característica es la del PI), pero sí la respuesta a la referencia:

$$\frac{Y}{R}=\frac{(C_{PI}+K_{ff})\,G}{1+C_{PI}\,G}$$

> Se interpretó "PIF" como *PI con feedforward*. Si tu materia lo define distinto
> (p. ej. PI difuso), solo hay que añadir otra clase en `controllers/`.

## Cálculos incluidos

- **Ecuación característica de lazo cerrado:** $D_cD_g+N_cN_g=0$ → polos con `np.roots`.
- **Márgenes de estabilidad:** cruce de ganancia ($|L|=1$) → margen de fase; cruce de fase ($\angle L=-180^\circ$) → margen de ganancia.
- **Métricas temporales:** $T_r$ (10–90 %), $M_p$, $T_s$ (2 %), $e_{ss}$, IAE, ITAE, voltaje y corriente pico, caída y recuperación ante carga.
- **Diseño del PID por ubicación de polos** (exacto, 3 polos para 3 ganancias). Igualando
  $LJs^3+(a_1+K_tK_d)s^2+(a_0+K_tK_p)s+K_tK_i$ con $LJ(s+p)(s^2+2\zeta\omega_n s+\omega_n^2)$, con $a_1=Lb+RJ$, $a_0=Rb+K_tK_e$:

$$K_d=\frac{LJ(p+2\zeta\omega_n)-a_1}{K_t},\quad K_p=\frac{LJ(\omega_n^2+2\zeta\omega_n p)-a_0}{K_t},\quad K_i=\frac{LJ\,p\,\omega_n^2}{K_t}$$

- **Diseño del PI(F) con modelo de 1.er orden** ($G\approx K/(\tau s+1)$, $K=K_t/a_0$, $\tau=RJ/a_0$):

$$K_i=\frac{\tau\omega_n^2}{K},\quad K_p=\frac{2\zeta\omega_n\tau-1}{K},\quad K_{ff}=\frac1K$$

Las ganancias por defecto de `PID` y `PIF` salen de estas fórmulas para el motor por
defecto. Si cambias los parámetros del motor, usa `--design` para recalcularlas.

## Agregar un controlador

```python
from dcsim.controllers.base import Controller, register

@register("mi_ctrl")
class MiControlador(Controller):
    name = "Mi controlador"

    def compute(self, setpoint, measurement, dt):
        return self.saturate(2.0 * (setpoint - measurement))   # volts

    # Opcional: habilita polos y márgenes en el análisis
    # def transfer_function(self): return num, den
```

Impórtalo (por ejemplo en `dcsim/controllers/__init__.py`) y úsalo con
`python main.py --controllers pid mi_ctrl`.

## Ideas para ampliar

PD, lead/lag, LQR/LQI, control en cascada (corriente + velocidad), PI difuso, modelo
discreto exacto (ZOH), identificación de parámetros, límite de corriente.
