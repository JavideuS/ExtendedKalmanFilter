# Análisis ejercicio 1: Filtro de Kalman (versión de Javi)

Versión alternativa del análisis para compararla con `README.md`. Al final hay una sección con los puntos en los que discrepamos.

## Cómo se generan los resultados

Desde `KF/matlab/`:

1. `run_all_cases`: ejecuta el caso de referencia y los 5 casos de sensibilidad, guarda las figuras (EPS + PNG) en `graficas/<caso>/` y la tabla `graficas/summary.csv`.
2. `compare_cases`: genera las figuras comparativas en `graficas/comparacion/`.

Todos los casos usan la **misma semilla** (`rng(1)`), así que el mundo real (estado y ruido de los sensores) es idéntico en todos: las diferencias se deben solo al parámetro cambiado en el filtro.

**Resumen numérico** (`summary.csv`; RMS calculado con t ≥ 5 s; porcentajes sin contar k = 0):

| Caso | K_p final | K_v final [1/s] | RMS e_p [m] | RMS e_v [m/s] | e_p dentro de ±3σ | e_v dentro de ±3σ | r dentro de 3√s |
|---|---|---|---|---|---|---|---|
| Referencia | 0.132 | 0.093 | 0.40 | 0.38 | 100 % | 95 % | 99 % |
| σ_range = 0.1 | 0.360 | 0.800 | 0.52 | 1.11 | 26 % | 44 % | 27 % |
| σ_range = 50 | 0.029 | 0.003 | 20.43 | 1.74 | 42 % | 58 % | 100 % |
| σ_acc = 0.001 | 0.039 | 0.006 | 0.40 | 0.27 | 98 % | 66 % | 99 % |
| σ_acc = 50 | 0.628 | 3.048 | 0.73 | 3.44 | 100 % | 100 % | 99 % |
| μ₀ = [100; 100] | 0.132 | 0.093 | 0.39 | 0.37 | 88 % | 88 % | 90 % |

---

## 1. Caso de referencia

### Seguimiento de la posición (`KF_p_ref`)

![Posición, referencia](graficas/inicial/KF_p_ref.png)

- La estimación empieza en 20 m (real: 1 m) y en el **primer paso (t = 0.1 s)** ya cae a 2.4 m, dentro de ±3σ_p (error 1.29 m frente a 3σ_p = 2.86 m). A partir de ~1 s sigue a la posición real con errores de ±1 m.
- El filtro no necesita una **estimación** inicial precisa, pero sí una **incertidumbre** inicial honesta: corrige tan rápido porque Σ₀ = 10 ≫ Q = 1, así que la primera ganancia es K_p = 0.91 y se fía casi por completo del láser.
- **Entre 0.1 y 0.7 s la posición se queda ~1.2 m por encima de la real.** La causa es la velocidad: el láser corrige la posición en el primer paso, pero la velocidad estimada sigue siendo 18 m/s (real: 1.1 m/s), porque en ese paso K_v = 0.09. En cada predicción la posición avanza v·Δt ≈ 1.8 m y el láser tiene que volver a bajarla. Cuando la velocidad se corrige (18 → 16 → 13 → 10 → 8 → 6 → 4 m/s), el error de posición desaparece:

  | t [s] | p_μ − p_real [m] | v_μ [m/s] | v_real [m/s] | K_p | K_v [1/s] |
  |---|---|---|---|---|---|
  | 0.1 | 1.29 | 18.28 | 1.10 | 0.91 | 0.09 |
  | 0.3 | 1.17 | 13.33 | 1.30 | 0.41 | 0.86 |
  | 0.5 | 1.19 | 8.38 | 1.50 | 0.40 | 0.99 |
  | 0.7 | 0.22 | 4.15 | 1.70 | 0.38 | 0.78 |

- La línea amarilla del láser empieza en 0 en t = 0: no es una medida real, `z(1)` nunca se rellena porque el bucle empieza en `i = 2`.

### Velocidad (`KF_v_ref`)

La velocidad converge más despacio (dentro de ±3σ_v desde t ≈ 0.7 s, error pequeño a partir de ~1.5 s) porque **nunca se mide directamente**: el filtro la deduce de cómo cambian las medidas de posición.

### Innovación (`KF_k_ref`, arriba)

![Innovación y ganancia, referencia](graficas/inicial/KF_k_ref.png)

- La innovación r = z − Cμ̄ es **la medida del láser menos la posición que predijo el filtro**: lo sorprendido que está el filtro con cada medida. En un robot real es la única comprobación posible, porque el error real (que necesita p_real) no se puede calcular.
- **El primer punto se sale de 3√s** (|r| = 21.6 m frente a 3√s ≈ 10 m): el filtro esperaba una sorpresa de ~3.3 m (1σ) y fue 6.5 veces mayor. La causa es Σ₀: dice "mi error inicial es de ±3.2 m (1σ)", pero el error real es de 19 m. **La creencia inicial es sobreconfiada.**
- **Entre 0.2 y 0.9 s, r es siempre negativa** (−2 a −4 m): una sorpresa que no cambia de signo indica un sesgo. El filtro predice posiciones demasiado altas porque su velocidad es demasiado alta (el mismo efecto que en la posición).
- A partir de ~1 s, r oscila alrededor de 0 sin patrón (correlación entre innovaciones consecutivas: 0.05), como en un filtro bien ajustado, y el 99 % de los puntos están dentro de 3√s.
- En la gráfica de posición, las innovaciones que salen de ±3σ_p **no** son un problema: esas bandas son del error de estimación. r incluye además el ruido del láser (s = CΣ̄Cᵀ + Q), y su banda correcta es 3√s.

### Ganancia de Kalman (`KF_k_ref`, abajo)

- La gráfica tiene **dos ejes Y distintos** (K_p a la izquierda, sin unidades; K_v a la derecha, en 1/s). Que las curvas se crucen no significa nada.
- **Qué significa K:** cuánto de la sorpresa r pasa a cada estado: p ← p̄ + K_p·r, v ← v̄ + K_v·r. Si el láser marca 1 m más de lo previsto, la posición sube 0.13 m y la velocidad 0.093 m/s ("más lejos de lo esperado → probablemente más rápido de lo que creía"). Que las dos sean positivas se debe a que los errores de p y v están positivamente correlados (Σ̄_pv > 0), porque K_v = Σ̄_pv / s.
- **Forma:** K_p empieza en 0.91 (Σ̄ ≫ Q, se fía del láser) y baja al reducirse la incertidumbre. K_v empieza pequeña (0.09) porque Σ₀ es diagonal (p y v incorreladas): una sorpresa en posición todavía no dice nada de la velocidad. La matriz A crea esa correlación (Σ̄_pv = Δt·10 = 1 tras el primer paso), K_v sube a ~1.0 en t = 0.4 s mientras corrige los 18 m/s, y luego baja.
- **Estado estacionario:** cada predicción añade incertidumbre (R) y cada medida la reduce. Cuando las dos se equilibran, Σ̄ deja de cambiar y K también: K_p = 0.132, K_v = 0.093 desde t ≈ 4 s.
- **K y Σ no dependen de las medidas**, solo de A, C, R, Q y Σ₀: son idénticas en cada ejecución (solo cambian μ y los errores).

### Elipses de covarianza (`KF_sigma_ref`)

![Elipses, referencia](graficas/inicial/KF_sigma_ref.png)

Cada elipse es la creencia del filtro en un instante: la región donde cree que está el estado real (p, v) con un 95 % de probabilidad. Se dibuja una cada 0.5 s durante los primeros 5 s (el color indica el tiempo).

- **Centro** = estimación μ; **tamaño** = incertidumbre; **inclinación** = correlación entre los errores.
- **t = 0:** círculo de radio ~7.7 en (20, 20). Es un círculo porque Σ₀ = diag(10, 10): errores **incorrelados y con la misma varianza**. El estado real (1, 1) queda muy fuera: otra vez la Σ₀ sobreconfiada.
- **t = 0.5 s:** elipse estrecha en p (el láser ya ha fijado la posición) y alta en v (la velocidad sigue siendo incierta y errónea, ~8 m/s), y ya inclinada (la correlación se ha formado).
- **Después:** las elipses se encogen, se desplazan a la derecha (el robot avanza) y hacia arriba (la velocidad crece con la aceleración de 1 m/s²). Los centros dibujan el movimiento: p de 0 a ~20 m, v de 1 a ~6 m/s.
- **A partir de ~2 s dejan de encogerse:** mismo tamaño e inclinación, es el estado estacionario (el mismo momento en que K se vuelve constante). La inclinación positiva indica correlación positiva entre los errores de p y v (coeficiente 0.69).

### Consistencia

Salvo el transitorio inicial (causado por la Σ₀ sobreconfiada), los errores de posición y velocidad y la innovación quedan dentro de sus bandas de 3σ (100 %, 95 % y 99 %). Las bandas además **se ajustan** al error real: no son mucho más anchas. El filtro es consistente.

---

## 2. Error inicial mayor: μ₀ = [100; 100]

![Comparación μ₀](graficas/comparacion/comp_mu0.png)

![Ganancias μ₀](graficas/comparacion/comp_mu0_K.png)

- **Converge igual:** posición y velocidad llegan al valor real, solo que más tarde (velocidad dentro de sus bandas desde 1.3 s, frente a 0.6 s en la referencia). Después el comportamiento es idéntico.
- **K y Σ son exactamente las mismas** que en la referencia (las dos líneas de `comp_mu0_K` coinciden): en el KF lineal no dependen de μ₀.
- Consecuencia: **el filtro no puede saber que su estimación inicial es mala**; solo sabe lo que le dice Σ₀. Si se sospecha que la estimación inicial es mala, la solución es una Σ₀ más grande (honesta), que da una K inicial mayor y una corrección más rápida.
- **Las bandas son idénticas** a las de la referencia (3σ_p = 1.089 m en las dos); parecen más pequeñas solo porque el eje Y llega a 100 en vez de a 20.
- **No se cumplen al principio:** el error está fuera de ±3σ hasta 1.3 s y |r| supera 3√s durante ~1 s (|r| ≈ 20 frente a una banda de ~4). Σ₀ es todavía más sobreconfiada que en la referencia: error inicial de 99 frente a 3σ₀ = 9.5. Por eso solo el 88–90 % de los puntos están dentro.
- Las elipses acaban con el mismo tamaño e inclinación (misma Σ) y los centros convergen a la misma trayectoria; la escala del eje es lo que confunde.

---

## 3. Regla general: K depende del cociente R/Q

Antes de comparar los casos de sensibilidad, la idea que los une:

> **K depende de cuánto desconfía el filtro de su modelo (R) en comparación con su sensor (Q).**
> - σ_acc está en **R** (ruido del modelo): σ_acc **pequeña** → se fía del modelo → **K baja**.
> - σ_range está en **Q** (ruido del sensor): σ_range **pequeña** → se fía del láser → **K alta**.

| Comportamiento | Casos | Resultado |
|---|---|---|
| Se fía del sensor (K alta) | σ_acc = 50, σ_range = 0.1 | Reacciona rápido, estimación ruidosa |
| Se fía del modelo (K baja) | σ_acc = 0.001, σ_range = 50 | Estimación suave, lenta, con deriva |

- **K alta = filtro agresivo, memoria corta:** cada medida mueve mucho la estimación, así que corrige rápido pero también deja pasar el ruido del láser.
- **K baja = memoria larga:** promedia muchas medidas, así que la estimación es suave, pero tarda en reaccionar y acumula los errores del modelo.

En los dos grupos el mundo real es el mismo (σ_acc = 1, σ_range = 1): lo que cambia es lo que el filtro **cree** sobre el ruido.

**Consistencia ≠ precisión.** Las bandas de ±3σ son lo que el filtro afirma sobre su propio error. Estar dentro de las bandas no significa estimar bien, sino ser honesto (o pesimista); salirse no significa estimar mal, sino afirmar más precisión de la que se tiene.

---

## 4. Acelerómetro (σ_acc = 0.001 y 50 en el filtro)

![Comparación acelerómetro](graficas/comparacion/comp_acc.png)

![Ganancias acelerómetro](graficas/comparacion/comp_acc_K.png)

### Suavidad frente a deriva

- **σ_acc = 0.001** da la estimación **más suave pero con deriva**. Con R ≈ 0, la predicción casi no añade incertidumbre, pero cada medida sigue quitándola: no hay equilibrio y Σ y K **siguen bajando** durante los 10 s (K_p = 0.039 en t = 10 s y bajando; con la escala logarítmica la curva toca el borde del eje, pero no llega a 0). El filtro se comporta como si promediara todas las medidas desde t = 0: casi ignora el láser y acumula el error real del acelerómetro, que sí tiene ruido.
- **σ_acc = 50** no tiene deriva, pero la velocidad es **muy ruidosa** (±7 m/s): K_v ≈ 3 hace que se deduzca casi solo de diferencias entre medidas ruidosas del láser. K se estabiliza en ~0.5 s porque una R grande hace que el equilibrio llegue enseguida.
- **Durante los primeros 1.5–2 s, σ_acc = 0.001 y la referencia tienen exactamente la misma K:** al principio domina la Σ₀ grande y R es despreciable en comparación. Solo se separan cuando Σ se ha reducido hasta la escala de R. Por eso σ_acc = 0.001 parece igual que la referencia al principio.

### Consistencia

- **σ_acc = 0.001 es el filtro sobreconfiado:** ±3σ_v se reduce hasta ±0.10 m/s, mientras el error real de velocidad no baja de esa escala. Solo el 66 % de los errores de velocidad quedan dentro. Su estimación no es mala (RMS 0.27 m/s), pero **afirma ser mucho mejor de lo que es**: un robot que planificara con esa Σ se equivocaría.
- La innovación **no** delata este problema (99 % dentro de 3√s): con Σ̄ → 0, s → Q, y la innovación está dominada por el ruido del láser. La sobreconfianza se ve en la **velocidad** y en las elipses.
- **σ_acc = 50 es subconfiado:** errores de ±7 m/s dentro de unas bandas de ±18.7 m/s (100 % dentro). Las bandas son "verdad", pero demasiado anchas para ser útiles.

### Elipses

- **Más ruidosa: σ_acc = 50.** Elipses enormes y casi verticales (estrechas en p, que mide el láser; gigantes en v), y sus centros saltan arriba y abajo con el ruido de la velocidad. No se reduce la incertidumbre en velocidad: solo se desplaza.
- **Más correlada: σ_acc = 0.001** (coeficiente 0.86, frente a 0.69 en la referencia y 0.62 con σ_acc = 50). Elipses pequeñas, finas e inclinadas: casi toda la información viene de integrar el modelo, y la dinámica liga p con v (p acumula v·Δt), así que los dos errores van de la mano.

---

## 5. Telémetro (σ_range = 0.1 y 50 en el filtro)

![Comparación telémetro](graficas/comparacion/comp_range.png)

![Ganancias telémetro](graficas/comparacion/comp_range_K.png)

Es la imagen especular del acelerómetro, y más extrema.

### Precisión frente a ruido

- **σ_range = 0.1** sigue al láser: **sin deriva y con la recuperación más rápida** (velocidad corregida en ~0.3 s), pero **ruidosa** (velocidad ±2 m/s). Las dos ganancias son mayores que en la referencia: K_p = 0.36 (×2.7) y K_v = 0.80 (×8.6).
- **σ_range = 50** casi ignora el láser: K_p = 0.029 y K_v = 0.003, es decir, **~12× y ~240× menores** que con σ_range = 0.1 (en escala logarítmica cada línea de la rejilla es ×10). Sigue integrando su velocidad inicial errónea de 20 m/s, y el error de posición llega a **51 m en t ≈ 3 s** (RMS 20 m en la segunda mitad). Es suave pero muy lento: a t = 10 s la velocidad aún tiene ~1 m/s de error.

### Consistencia

- **σ_range = 0.1 es sobreconfiado:** el filtro espera 3√s = 0.38 m, pero el ruido real del láser es σ = 1 m, así que casi cualquier medida le sorprende (solo el 27 % de las innovaciones dentro). ±3σ_p = ±0.18 m: solo el 26 % de los errores de posición y el 44 % de los de velocidad quedan dentro.
- **σ_range = 50 es subconfiado con el láser, pero sobreconfiado con su estado durante el transitorio.** La innovación está siempre dentro (banda de ±152 m), pero el error de posición está **fuera de ±3σ_p hasta 5.9 s** y el de velocidad hasta 4.3 s (solo 42 % y 58 % dentro). Corrige tan despacio que la Σ₀ sobreconfiada sigue pesando durante segundos en lugar de 0.5 s.

### Innovaciones correladas

Con σ_range = 50 la innovación no es ruido aleatorio: forma una curva suave (sube hasta ~50 m y vuelve a bajar) que reproduce el error de posición. La correlación entre innovaciones consecutivas es **0.99**, frente a 0.05 en la referencia y −0.02 con σ_range = 0.1. En un filtro bien ajustado las innovaciones son **blancas** (cada sorpresa es ruido independiente); si están correladas, el filtro no está corrigiendo su error y está mal ajustado.

### Elipses

- **Más ruidosa: σ_range = 0.1.** Elipses diminutas (incertidumbre casi nula, sobreconfiada) cuyos centros saltan de forma irregular con cada medida del láser.
- **Más correlada: σ_range = 50** (coeficiente 0.84, frente a 0.67 con σ_range = 0.1). El láser es demasiado débil para frenar la incertidumbre: la de posición crece (acumula la velocidad incierta) y las elipses se estiran a lo largo de una recta inclinada. Con σ_range = 0.1 el láser fija la posición en cada paso y la correlación tiene menos tiempo de formarse.

---

## 6. Preguntas finales

### 1. ¿Por qué haría falta una simulación Monte Carlo?

Monte Carlo aquí significa **repetir la misma simulación muchas veces con ruido aleatorio distinto y promediar los resultados** (no confundir con la localización Monte Carlo / filtro de partículas). Cada resultado de una sola ejecución (RMS, % dentro de las bandas) depende de esa muestra concreta de ruido, así que es en sí mismo un número aleatorio y puede engañar.

Ejemplo de nuestros resultados: en nuestra única ejecución, σ_acc = 0.001 tiene **menos** error de velocidad que la referencia (0.27 frente a 0.38 m/s). Con 2000 ejecuciones (comprobación con una reimplementación independiente de las mismas ecuaciones en Python, t ≥ 5 s) es al revés:

| Caso | RMS e_p medio [m] | RMS e_v medio [m/s] |
|---|---|---|
| **Referencia** | **0.349** | **0.357** |
| μ₀ = [100; 100] | 0.351 | 0.358 |
| σ_range = 0.1 | 0.531 | 1.056 |
| σ_acc = 0.001 | 0.609 | 0.482 |
| σ_acc = 50 | 0.728 | 3.464 |
| σ_range = 50 | 20.081 | 1.723 |

Monte Carlo también permite comprobar estadísticamente que se cumple el 99.73 % dentro de ±3σ, en lugar de estimarlo a ojo con una sola curva.

### 2. ¿Cómo tratan los errores el mundo real y el filtro?

No son una versión grande y una pequeña del mismo módulo; tienen papeles distintos:

| | mod_RW (realidad) | mod_OB (estimador) |
|---|---|---|
| Estado real | Lo conoce exactamente; el movimiento es perfecto (sigue u_cmd) | Nunca ve x_real ni u_cmd |
| Ruido | **Muestrea** valores concretos (σ·randn) y los suma a las **salidas de los sensores** (u y z) | Nunca ve esos valores; solo conoce su **estadística**, modelada como covarianzas R y Q |
| Función | Generar los datos | Estimar el estado a partir de los datos ruidosos |

Es decir: la realidad genera el ruido; el filtro solo sabe lo grande que suele ser.

### 3. ¿Por qué el filtro tiene R si el mundo real no tiene ruido en la transición de estado?

El estado real no tiene ruido porque los actuadores son perfectos. Pero el filtro **no tiene el comando perfecto u_cmd**: solo tiene la lectura del acelerómetro, u = u_cmd + ε. Su predicción x̄ = Ax + B·u contiene en cada paso un error B·ε, que desde el punto de vista del filtro es ruido de proceso, y R lo describe. Si se ignora (R ≈ 0, caso σ_acc = 0.001), el filtro se vuelve sobreconfiado y deriva.

### 4. ¿Por qué R = B·σ_acc²·Bᵀ?

- El error del acelerómetro ε es **un solo número** (1×1), pero el estado tiene **dos** componentes.
- Su efecto sobre el estado es **B·ε**: Δt²/2·ε en posición y Δt·ε en velocidad.
- La covarianza de una transformación lineal es Cov(B·ε) = B·Cov(ε)·Bᵀ = **σ²·B·Bᵀ**, una matriz 2×2 (m², m²/s, m²/s²).
- Los términos fuera de la diagonal no son cero: los errores de posición y velocidad están **correlados** porque vienen del mismo error del acelerómetro (R tiene rango 1).

### 5. ¿Qué caso es el estimador óptimo?

**El caso de referencia.** Según la teoría, para un sistema lineal con ruido gaussiano el KF es el estimador óptimo (mínimo error cuadrático medio) **cuando su modelo de ruido coincide con la realidad**. En la simulación el ruido es gaussiano (se genera con `randn`), y solo en la referencia R y Q coinciden con el ruido real (σ_OB = σ_RW). Lo confirman:

- **Consistencia:** es el único caso de ruido cuyas bandas se ajustan al error real (95–100 % dentro, sin ser excesivamente anchas).
- **Monte Carlo:** menor RMS medio (0.349 m / 0.357 m/s); todos los casos mal ajustados son peores. μ₀ = [100; 100] es prácticamente igual una vez corregido el error inicial (misma K y misma Σ).

Matices:
- **Óptimo no significa perfecto:** significa el menor error alcanzable en promedio con este ruido. El error sigue siendo de ~0.35 m.
- **Ni siquiera la referencia es óptima durante los primeros ~0.5 s**, porque Σ₀ no corresponde al error inicial real (19 frente a 3σ₀ = 9.5). Es óptima en estado estacionario.
- Con ruido no gaussiano el KF sigue siendo el mejor estimador **lineal**, aunque no necesariamente el mejor en absoluto.

---

## Diferencias con `README.md`

| Tema | `README.md` | Esta versión |
|---|---|---|
| Primera innovación | Se atribuye al mal estado inicial | Causa concreta: Σ₀ sobreconfiada (3σ₀ = 9.5 frente a un error de 19) |
| Posición entre 0.1 y 0.7 s | No se comenta | Desfase de ~1.2 m causado por la velocidad aún errónea |
| K_v al principio | "Al mínimo movimiento" cambia | Empieza pequeña porque Σ₀ es diagonal; la correlación la crea A, no el movimiento del robot |
| σ_range = 50, consistencia | "Bandas demasiado separadas" (subconfiado) | Subconfiado con el láser, pero el **estado** está fuera de ±3σ hasta 5.9 s |
| σ_range = 50, innovación | No se comenta | Innovaciones correladas (0.99): señal de filtro mal ajustado |
| σ_acc = 0.001, innovación | "Varios círculos sobresalen" | 99 % dentro: la sobreconfianza se ve en la velocidad, no en la innovación |
| Introducción del acelerómetro | Q en el denominador de K, R "solo se suma" | R también llega a K a través de Σ̄ (numerador y denominador) |
| μ₀ = [100; 100], bandas | Mismas bandas (escala del eje) | Igual, y además fuera de ellas hasta 1.3 s |
| Regla general | No aparece | Tabla espejo R/Q: qué casos se fían del sensor y cuáles del modelo |
| Pregunta 1 (Monte Carlo) | Breve | Ejemplo concreto y tabla de 2000 ejecuciones |
| Pregunta 2 | "En RW el sistema conoce los errores" | RW muestrea el ruido; OB solo conoce su estadística |
| Pregunta 5 | Referencia, argumentado con las gráficas | Referencia, con la teoría (modelo coincidente) y Monte Carlo |
