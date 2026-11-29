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

## Interfaz gráfica (diagrama de bloques en tiempo real)

```bash
python gui.py                                         # abre la ventana y empieza a simular
python gui.py --plugin examples/custom_controller.py  # agrega tu controlador (ON-OFF) a los bloques
python gui.py --plugin a.py --plugin b.py             # --plugin se puede repetir
```

Es el mismo simulador (`DCMotor`, controladores, análisis), pero armado con bloques que se
conectan con el ratón. La simulación corre **continuamente mientras editas**: cambias una
ganancia, un cable o un bloque y ves el efecto al instante, sin volver a ejecutar nada ni
leer la terminal. tkinter viene con Python (en Linux: `sudo apt install python3-tk`);
las gráficas usan matplotlib incrustado en la ventana.

### La ventana

| Zona | Qué hace |
|---|---|
| Barra superior | Pausa/Continuar, Reiniciar, **Velocidad** de simulación (0.1× a 10×), **Ventana** de tiempo (2 s, 5 s, 10 s, 20 s o Todo), **V máx**, menú *Agregar bloque*, *Plantillas*, *Modo conectar*, y exportar *PNG* / *CSV* |
| Diagrama (arriba) | Los bloques y sus cables. Cada bloque tiene su **nombre arriba** y, dentro, su valor en vivo (p. ej. el Motor muestra ω en rad/s e i en A) |
| Gráficas (abajo) | Una gráfica por cada bloque *Gráfica* del diagrama, que avanza en tiempo real |
| Propiedades (derecha) | Parámetros del bloque seleccionado, y análisis teórico si es Controlador o Motor |
| Barra de estado | Último mensaje (conexiones hechas, errores) y, a la derecha, tiempo simulado, estado y factor de tiempo real |

La línea divisoria entre el diagrama y las gráficas se puede arrastrar; el diagrama tiene
barras de desplazamiento si lo haces más grande que la ventana.

### Bloques

| Bloque | Entradas | Salidas | Parámetros editables |
|---|---|---|---|
| **Referencia** | — | `r` (velocidad deseada, rad/s) | Tipo (Escalón / Cuadrada / Senoidal), amplitud, instante de inicio, frecuencia |
| **Controlador** | `r` (referencia), `y` (velocidad medida) | `u` (voltaje) | *Tipo* (P, PID, PIF y cualquier controlador registrado) y las ganancias de ese controlador (`kp`, `ki`, `kd`, `tf`, `kff`, …) |
| **Motor** | `V` (voltaje), `T` (par de carga, entra por arriba) | `ω` (velocidad), `i` (corriente) | R, L, Ke, Kt, J, b |
| **Carga** | — | `T` (par de perturbación, N·m) | Tipo (Escalón / Cuadrada / Senoidal), par, inicio, frecuencia |
| **Sensor** | `ω` | `y` (velocidad medida) | Ruido σ (desviación estándar, rad/s) |
| **Gráfica** | una entrada que acepta **varios cables** de cualquier tipo | — | Nombre (es el título de la gráfica) |

Las señales de prueba se evalúan igual que en `main.py`: el *Escalón* vale 0 hasta el
instante de inicio y luego la amplitud; la *Cuadrada* alterna entre 0 y la amplitud con la
frecuencia dada; la *Senoidal* es `amplitud·sin(2πf(t−t₀))`. Por defecto la Referencia es un
escalón de 100 rad/s en 0.1 s y la Carga un escalón de 0.02 N·m en 2 s (los mismos valores
que usa la CLI). Todos los bloques se pueden renombrar desde el panel; si repites un nombre
se le agrega un número (`Motor`, `Motor 2`).

### Cómo se conectan los bloques

Las conexiones se validan por **tipo de señal**: referencia (`speed_ref`), velocidad (`speed`),
voltaje, par y corriente. Cada entrada solo acepta lo que tiene sentido físico: la entrada `r`
del controlador solo recibe una Referencia, `y` solo una velocidad (del Motor o de un Sensor),
`V` del motor solo un voltaje, etc. La Gráfica acepta todo. Si intentas algo incompatible
(p. ej. Referencia → Motor) no se hace y la barra de estado explica por qué.

Hay tres formas de conectar, todas equivalentes:

1. **Arrastrar** desde el punto ● de salida (borde derecho de un bloque) hasta el bloque destino.
2. **Clic–clic:** clic en el punto ● de salida y luego clic en el bloque destino (`Esc` cancela).
3. **Modo conectar:** activa la casilla, haz clic en un bloque y luego en otro.

Al soltar sobre un bloque se elige **automáticamente la entrada compatible**: Referencia → PID
cae en `r`, Motor `ω` → PID cae en `y`. En las formas 1 y 2 conectas **la salida concreta** de
la que partiste (p. ej. solo `ω` o solo `i` del Motor). En el *Modo conectar* (forma 3) no eliges
puerto, así que se conectan **todas** las salidas del origen que tengan una entrada compatible
en el destino: Motor → Gráfica dibuja ω **e** i.

Reglas de los cables:

- Una entrada normal admite **un solo cable**; si conectas otro, **reemplaza** al anterior (así
  se inserta un Sensor: Sensor → PID reemplaza al cable directo Motor → PID).
- Una salida puede alimentar **varios** destinos (la Referencia va al PID y a una Gráfica).
- Las entradas de la Gráfica admiten **todos los cables** que quieras.
- Los cables se dibujan ortogonales, con el color del tipo de señal (azul referencia, naranja
  velocidad, verde voltaje, rojo par, morado corriente). El trazado evita cruzar bloques; la
  realimentación se dibuja por debajo. Clic en un cable lo selecciona (queda más grueso).
- La perturbación entra al motor **por arriba**, como en un diagrama de bloques clásico.

### Cómo calcula la simulación

`dcsim/blocks.py` es el motor de bloques y **no depende de la interfaz** (se puede usar o probar
sin abrir ventanas). `Diagram.step()` avanza un periodo de muestreo (`dt = 1 ms`, igual que
`simulate()`) en tres fases:

1. **Evaluar:** cada bloque calcula sus salidas a partir de sus entradas, resolviendo
   dependencias de forma recursiva y una sola vez por paso (importante: los controladores
   tienen estado). El Motor **no tiene transmisión directa**: sus salidas (ω, i) salen del
   estado actual, por eso el lazo cerrado Controlador ↔ Motor no es un lazo algebraico.
2. **Registrar:** cada Gráfica guarda el valor de las señales que le llegan, cada 5 pasos
   (200 muestras/s), en un buffer de 60 000 puntos por señal (≈5 min; al llenarse descarta lo
   más antiguo).
3. **Avanzar:** el Motor se integra con RK4 (5 subpasos por periodo, retenedor de orden cero)
   usando el voltaje —saturado a ±V máx— y el par de carga de ese instante.

El tiempo es `t = k·dt` (no se acumula), de modo que el resultado coincide **bit a bit** con
`simulate()` para el mismo lazo, con y sin ruido (verificado para PID, PIF y P).

Casos particulares:

- **Controlador con entradas sin conectar:** entrega 0 V y no ejecuta su cálculo (así la
  integral no se acumula mientras terminas de cablear); el bloque muestra «sin conexión».
- **Motor sin voltaje o sin carga conectados:** usa 0 V / 0 N·m.
- **Lazos algebraicos** (p. ej. dos Sensores en círculo): se corta el lazo y aparece una
  advertencia en la barra de estado.
- **V máx** (barra superior) limita el voltaje del motor y los límites `u_min/u_max` de todos los
  controladores (así el anti-windup trabaja con el límite real).

### Tiempo real

Un temporizador de 30 ms redibuja la ventana. En cada cuadro se mide el tiempo real
transcurrido y se avanza la simulación esa cantidad × la *Velocidad* elegida. Si la computadora
no alcanza (típico a 5×–10× con varios lazos) se gasta como máximo ~22 ms por cuadro y la
simulación se queda atrás en lugar de congelar la ventana; el **factor** que aparece abajo a
la derecha (`×1.00 del tiempo real`) indica cuánto se está logrando realmente.

**Reiniciar** pone `t = 0`, el estado del motor y de los controladores en cero y borra las
gráficas, sin cambiar el diagrama ni los parámetros. Mientras no reinicies, la simulación sigue
indefinidamente; para repetir un escalón reinicia, o usa una Referencia *Cuadrada*.

### Edición en vivo

- **Parámetros:** cada uno tiene una caja de texto (Enter o salir del campo para aplicar, admite
  valores fuera del rango del *slider*) y un *slider*. Los cambios se aplican en el siguiente
  paso de simulación. Al cambiar un parámetro del **Motor** se conserva su estado (velocidad y
  corriente), así que ves la transición real; R, L, Ke, Kt, J y b deben ser > 0.
- **Tipo de controlador:** al elegir otro se crea una instancia nueva (con sus ganancias por
  defecto) y los cables se conservan. El bloque toma el nombre del controlador (`PID`, `PIF`…).
- **Auto-sintonizar** (PID y PIF): llama a `design.py` con los parámetros del motor actual
  (los mismos objetivos de `main.py --design`: PID por ubicación de polos con ωn = 40 rad/s,
  ζ = 0.8, p = 60; PIF con ωn = 20 rad/s, ζ = 0.9). Úsalo después de cambiar R, L, J, etc., como
  recuerda la sección de diseño. Si el diseño sale con ganancias negativas, avisa y no cambia nada.
- **Análisis teórico** en el panel: para un **Controlador** cuyo lazo está cerrado (su `u` va a
  la `V` de un Motor y la `y` vuelve desde la `ω` de ese mismo Motor, directa o pasando por
  Sensores) muestra polos de lazo cerrado, estabilidad y márgenes de fase y ganancia, y se
  recalcula al mover cualquier parámetro. Si el controlador no es lineal (como el ON-OFF) lo
  indica. Para un **Motor** muestra polos de lazo abierto, ganancia estática G(0) y constantes
  de tiempo.

### Gráficas

Cada bloque *Gráfica* es un eje: dibuja todas las señales cableadas a él, con leyenda
(`Motor ω`, `PID u`, …; con varios motores o controladores los nombres los distinguen). La
referencia se dibuja con línea punteada. El eje de tiempo se desplaza según la *Ventana*
elegida (o muestra todo desde 0 con «Todo») y el eje vertical se ajusta solo a los datos
visibles. Quitar un cable quita la curva; las curvas de un cable nuevo empiezan en el instante
en que lo conectas.

- **PNG** guarda la figura tal como se ve.
- **CSV** guarda **todos** los datos acumulados en formato largo, con columnas
  `grafica, senal, t_s, valor` (una fila por muestra y señal), fácil de abrir en Excel o pandas.

### Plantillas

| Plantilla | Contenido |
|---|---|
| **Lazo cerrado con PID** (por defecto) | Referencia → PID → Motor, realimentación de ω, Carga sobre el motor, y dos gráficas: *Velocidad* (referencia y ω) y *Voltaje y corriente* |
| **Comparar PID vs PIF** | Dos lazos en paralelo (PID y PIF, cada uno con su Motor) con la **misma** Referencia y la **misma** Carga, y gráficas comparativas de velocidad y voltaje |
| **Vacío** | Lienzo en blanco para armar tu propio diagrama |

Cargar una plantilla reemplaza el diagrama actual (conserva V máx, velocidad y ventana).

#### Plantilla «PID con banda transportadora»

Lazo cerrado Referencia → PID → Motor donde el motor mueve una **banda transportadora**
(bloque **Banda**, también disponible en *Agregar bloque → Banda transportadora*). La
banda es la carga mecánica del motor y se modela con un rodillo de radio `r` y una masa
`m` sobre la banda:

- **Par de carga:** `T = r·(μ·m·g·tanh(ω/0.5) + c·r·ω)` (fricción seca suavizada más
  fricción viscosa). Entra al motor por su puerto `T`, así que el bloque Banda toma `ω`
  del Motor y le devuelve `T`; el lazo no es algebraico porque el Motor no tiene
  transmisión directa.
- **Velocidad lineal:** la salida `v = r·ω` [m/s] se puede enviar a una Gráfica.
- **Inercia reflejada:** la banda suma `m·r²` a la inercia `J` del Motor. La plantilla ya
  lo hace y re-sintoniza el PID. Si cambias `m` o `r` después, ajusta `J` a mano
  (`J = J_motor + m·r²`) y pulsa **Auto-sintonizar**.

Parámetros editables de la Banda: masa en banda `m` [kg], radio del rodillo `r` [m],
fricción seca `μ` y fricción viscosa `c` [N·s/m]. Valores por defecto: m = 2 kg,
r = 0.02 m, μ = 0.05, c = 0.2 (≈ 0.03 N·m de par a 100 rad/s, es decir, 2 m/s de banda).

### Atajos y detalles de uso

| Tecla / gesto | Efecto |
|---|---|
| Arrastrar un bloque | Lo mueve (los cables lo siguen) |
| Clic en bloque / cable | Lo selecciona y muestra sus propiedades |
| `Supr` o `Retroceso` (con el diagrama enfocado) | Borra el bloque o cable seleccionado; también hay botones *Eliminar* en el panel |
| `Esc` | Cancela una conexión a medias |
| Clic en zona vacía | Quita la selección |

Borrar un bloque borra también sus cables. Los bloques nuevos aparecen cerca de la esquina
superior izquierda del diagrama; arrástralos a su lugar.

### Límites actuales

- Los diagramas **no se guardan** entre sesiones (sí se exportan los datos y la gráfica).
- El Sensor solo mide velocidad; no hay sensor de corriente ni controlador en cascada.
- El análisis de polos y márgenes solo existe para controladores lineales con el lazo cerrado
  como se describió arriba.
- Una referencia *Cuadrada* o *Senoidal* arranca en `t₀`; antes de ese instante vale 0.

### Cómo extender la interfaz

- **Controlador nuevo:** regístralo con `@register` como se explica en *Agregar un controlador* y
  cárgalo con `python gui.py --plugin tu_archivo.py` (o impórtalo en `dcsim/controllers/__init__.py`).
  Aparece en *Agregar bloque → Controlador* y en el selector *Tipo*, y sus parámetros salen
  automáticamente del método `params()` de tu clase.
- **Bloque nuevo:** hereda de `Block` en `dcsim/blocks.py`, declara sus `inputs`/`outputs`
  (con `Port(nombre, etiqueta, tipo_de_señal)`), sus `param_specs()` y los métodos
  `evaluate()` (y `advance()` si tiene estado como el motor), y agrégalo a `BLOCK_TYPES`
  y al menú de `gui.py`. La interfaz dibuja puertos, valida cables y arma el panel de
  propiedades a partir de esa declaración.

## Estructura

```
main.py                    CLI: simula, analiza y grafica
gui.py                     Interfaz gráfica de bloques en tiempo real (tkinter)
dcsim/
  motor.py                 Planta: modelo, RK4 y cálculos analíticos (G(s), polos, ganancias)
  simulation.py            Lazo cerrado controlador <-> motor
  blocks.py                Bloques y diagrama conectable (motor de la GUI)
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
`python main.py --controllers pid mi_ctrl`. En la interfaz gráfica aparece solo como bloque
Controlador (ver *Cómo extender la interfaz*).

## Ideas para ampliar

PD, lead/lag, LQR/LQI, control en cascada (corriente + velocidad), PI difuso, modelo
discreto exacto (ZOH), identificación de parámetros, límite de corriente; en la interfaz:
guardar/cargar diagramas, sensor de corriente y bloques para control en cascada.
