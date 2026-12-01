# Análisis ejercicio 2: Filtro de Kalman Extendido (seguimiento con radar)

Seguimiento de una aeronave que vuela a velocidad y altitud constantes con un radar terrestre
que mide distancia oblicua `r` y ángulo de elevación `γ`. Estado `x = [x v y]ᵀ`, medida
`z = [r γ]ᵀ`, sin control.

- Modelos, jacobianos y dimensiones: `doc/modelos_EKF.pdf`.
- Código: `matlab/main.m` (parámetros, llamada y gráficas), `matlab/EKF_radar.m` (módulos
  `mod_RW` y `mod_OB`) y `matlab/noise_verification.m`. Esqueleto en `skeleton/`.
- Gráficas: `graficas/` (EPS para la memoria y PNG).

Se simulan `num_itr = 300` pasos de `Δt = 0.1 s` (30 s; el enunciado no fija la duración)
con semilla fija `rng(1)`.

## Situación inicial

Antes de mirar las gráficas conviene comparar el estado real con la creencia inicial, medido
en desviaciones típicas de Σ₀:

| | Real | μ₀ | Error | σ₀ = √Σ₀ | Error / σ₀ |
|---|---|---|---|---|---|
| x | 0 m | 100 m | 100 m | 10 m | 10σ |
| v | 100 m/s | 50 m/s | 50 m/s | 5 m/s | 10σ |
| y | 1000 m | 500 m | 500 m | 10 m | 50σ |

La creencia inicial no es solo inexacta, sino **demasiado confiada**: los errores iniciales
están a 10σ–50σ de lo que el filtro cree posible. Por eso es esperable que al principio los
errores y las innovaciones queden fuera de sus márgenes; no es un fallo del filtro. Lo
importante es que lo corrija, y no es hasta los 13.7 s cuando los tres estados quedan dentro
de su margen de ±3σ.

## EKF_err_ref: error de estimación frente a 3σ

![Errores de estimación](graficas/EKF_err_ref.png)

### Convergencia de cada estado

- **x**: el error cae muy rápido al principio, porque el radar mide la posición (`r` y `γ`
  juntos determinan `x` e `y`), pero **no converge**: lo que parece una entrada en el margen
  a los 0.8 s es en realidad un **cambio de signo**. La estimación pasa de ir por delante
  (+100 m) a ir por detrás:

  | t [s] | 0 | 0.2 | 0.5 | 0.8 | 0.9 | 1.1 | ≈ 2 |
  |---|---|---|---|---|---|---|---|
  | eₓ [m] | +100 | +77 | +33 | +3.2 | −4.4 | −14 | ≈ −30 |

  En escala logarítmica, `|e|` cerca de cero aparece como un pico estrecho hacia abajo (la
  "V" a los 0.8 s); los demás picos hacia abajo de las gráficas de `x` y `v` son también
  cruces por cero, no momentos de error especialmente bajo. Tras el cruce, `x` **vuelve a
  salirse del margen** y no se queda dentro hasta los 11.3 s. La causa es la velocidad: en
  cada predicción la posición avanza `v·Δt` con una `v` estimada demasiado baja (error de unos
  −70 m/s, es decir, unos 7 m menos por paso). El radar vuelve a corregir `x`, pero la
  predicción la retrasa de nuevo, así que mientras `v` no se corrige, `x` va siempre
  arrastrada.
- **v**: es el más lento, no entra en el margen hasta los 13.7 s, pero a partir de ahí se
  mantiene dentro. El radar **nunca mide la velocidad**: la columna central de `H` es nula.
  El filtro solo la aprende de forma indirecta, a partir de cómo deriva `x` a lo largo de
  varios pasos, gracias a la correlación posición–velocidad que introducen `G` y los términos
  fuera de la diagonal de `R`. Es el mismo efecto que en `KF_v_ref` del ejercicio 1. Cuando
  `v` se corrige, `x` deja de tener algo que la empuje y se queda dentro del margen.

  Además, durante el primer segundo el error de `v` **empeora** (de −50 a −72 m/s a los
  0.9 s) en lugar de mejorar:
  - Tras la primera predicción, `G` introduce en `Σ̄` una correlación **positiva** entre `x`
    y `v`: "si voy adelantado en `x`, probablemente también voy rápido en `v`".
  - Pero el error inicial real tiene **signos opuestos**: `x` va por delante (+100 m) y `v`
    se queda corta (−50 m/s).
  - El radar indica "estás más atrás de lo que crees"; el filtro baja `x` y, a través de la
    correlación, **también baja `v`**, alejándola aún más del valor real.
  - Solo deja de empeorar cuando `x` cruza el valor real (el cambio de signo de los 0.8 s);
    a partir de ahí las correcciones de `v` van en la dirección correcta.

  Es decir, una `Σ₀` mal especificada (diagonal y demasiado confiada) no solo ralentiza la
  convergencia: puede hacer que el filtro **corrija en la dirección equivocada**.
- **y**: tiene las bandas más estrechas. Su error cruza por primera vez el margen a los 2.7 s,
  vuelve a tocarlo hacia los 4 s y a partir de los 4.4 s queda dentro de forma estable. Su
  fila de `G` es independiente (`y_k = y_{k−1}`): ninguna velocidad la desplaza, así que una
  vez el radar la corrige no hay nada en el modelo que la vuelva a sacar.

### Forma de las bandas ±3σ

| 3σ en t = | 0.1 s | 1 s | 5 s | 10 s | 20 s | 30 s |
|---|---|---|---|---|---|---|
| x [m] | 12.3 | 9.9 | 6.8 | 4.7 | 3.3 | 3.0 |
| v [m/s] | 15.0 | 12.3 | 2.2 | 0.86 | 0.54 | 0.52 |
| y [m] | 13.4 | 4.7 | 2.6 | 2.6 | 3.3 | 4.0 |

- **x y v**: las bandas solo disminuyen. Cada medida aporta información y el ruido de proceso
  es muy pequeño (σᵥ = 0.02 m/s), así que la incertidumbre no deja de bajar. La de `v` baja
  despacio porque se deduce de la posición en el tiempo: cuanto más tiempo se observa, mejor
  se estima la velocidad.
- **y**: la banda baja rápido al principio (mínimo de 2.5 m a los 6.7 s) y luego **vuelve a
  crecer** poco a poco hasta 4.0 m a los 30 s. Se debe a la **geometría del radar**:
  - Al principio la aeronave está casi en la vertical del radar (`x ≈ 0`), y `r` mide casi
    directamente la altitud con σᵣ = 5 m.
  - A medida que se aleja, la altitud depende sobre todo del **ángulo**: `y = r·sin γ`, así
    que un error de ángulo `δγ` se convierte en un error de altitud de aproximadamente
    `x·δγ`. A los 30 s (`x ≈ 3000 m`) eso son unos 3000 · 0.0087 ≈ 26 m por medida.
  - El filtro promedia muchas medidas, por lo que la banda queda muy por debajo de eso, pero
    crece con la distancia. `x`, en cambio, la determina sobre todo `r`, que es precisa, y su
    banda no crece.
  - Con `x` ocurre lo contrario: al principio (`x ≈ 0`) es ella la que depende del ángulo
    (error ≈ `y·δγ` ≈ 1000 · 0.0087 ≈ 9 m por medida), y al alejarse pasa a determinarla
    `r`. Los papeles de `x` e `y` se intercambian con la geometría, y por eso la banda de `x`
    solo baja mientras que la de `y` vuelve a subir.

  Es decir, en el EKF la precisión depende de la geometría del problema, algo que no ocurría
  en el KF lineal con un sensor que medía la posición directamente.

## EKF_inn_ref: innovaciones frente a 3√s

![Innovaciones](graficas/EKF_inn_ref.png)

- Las primeras innovaciones son grandes, por la mala creencia inicial: lo que el filtro
  espera medir está muy lejos de lo que mide el radar.
- Pasado ese transitorio, tanto `|r_r|` como `|r_γ|` quedan casi siempre por debajo de su
  banda. A partir de t = 10 s solo quedan fuera **2 de 201** puntos en `r` (a los 11.4 s y
  20.9 s) y **2 de 201** en `γ` (a los 13.1 s y 16.5 s). Son esperables: para una gaussiana
  bien calibrada en torno al 0.3 % de los puntos quedan fuera de 3σ, unos 0.5 por canal en
  201 pasos, y obtener 2 entra dentro de la variabilidad normal. Son puntos aislados
  atribuibles al ruido del radar, no a un problema del algoritmo.
- Las innovaciones no muestran ninguna tendencia (ni crecen ni se desplazan hacia un lado):
  parecen ruido aleatorio, que es lo que confirma que el modelo es correcto. Una tendencia
  indicaría un error en el modelo.
- Las bandas se estabilizan en 15.2 m (≈ 3σᵣ = 15 m) para `r` y 0.0262 rad (≈ 3σᵧ) para `γ`:
  la covarianza de la innovación `S` la domina `Q`. Una vez convergido, la predicción es mucho
  más precisa que una sola medida del radar.
- **Comprobación conjunta**: la innovación normalizada `rᵀ·S⁻¹·r` combina ambos canales
  teniendo en cuenta sus correlaciones. Si el filtro es consistente, su valor medio debe ser
  igual al número de medidas, `l = 2`. En la simulación vale **148** durante los primeros
  2 s (transitorio), **6.4** entre 2 y 10 s y **2.23** a partir de los 10 s.

Con los errores dentro de ±3σ y las innovaciones coherentes con `S` (`rᵀS⁻¹r` ≈ 2), el filtro
está **bien ajustado y es consistente** una vez superado el transitorio inicial.

## Verificación del ruido (noise_verification.m)

Este script no ejecuta el filtro: comprueba que el ruido que se introduce en el mundo real
(`mod_RW`) tiene la estadística que el filtro supone (`mod_OB`). Se generan N = 10 000
realizaciones del ruido de proceso `ε = L·η` y del ruido de medida `δ`, y se calculan su media
y covarianza muestrales. Es la misma idea que en Monte Carlo (la esperanza se aproxima por una
media muestral sin pesos), aplicada solo al ruido.

Valores analíticos (con Δt = 0.1 s, σᵥ = 0.02 m/s, σ_y = 0.1 m, σᵣ = 5 m, σᵧ = 0.5° = 0.0087 rad):

```
R = [ Δt²σᵥ²  Δtσᵥ²  0   ]   [ 4·10⁻⁶  4·10⁻⁵  0    ]        Q = [ σᵣ²  0   ] = [ 25  0         ]
    [ Δtσᵥ²   σᵥ²    0   ] = [ 4·10⁻⁵  4·10⁻⁴  0    ]            [ 0    σᵧ² ]   [ 0   7.62·10⁻⁵ ]
    [ 0       0      σ_y²]   [ 0       0       0.01 ]
```

Resultados de `noise_verification.m` (salida de MATLAB, redondeada a 4 decimales):

| | Muestral | Analítico |
|---|---|---|
| μ̂_ε | `[−0.0078; −0.0780; 0.3705]·10⁻³` | 0 |
| diag(Σ̂_ε) | `[0.0000; 0.0004; 0.0101]` | `[4·10⁻⁶; 4·10⁻⁴; 0.0100]` |
| μ̂_δ | `[−0.5646; 0.0052]·10⁻³` | 0 |
| Σ̂_δ | `[24.6638 0.0004; 0.0004 0.0001]` | `[25 0; 0 7.62·10⁻⁵]` |
| Error relativo máximo | 1.13 % (Σ̂_ε vs R), 2.36 % (Σ̂_δ vs Q) | ≈ √(2/N) ≈ 1.4 % |

- **Medias**: todas son del orden de 10⁻⁴–10⁻³, muy por debajo de la desviación típica de la
  propia media muestral (σ/√N: por ejemplo 5/√10000 = 0.05 m para `δᵣ`). Se pueden
  considerar nulas: el ruido no tiene sesgo.
- **Covarianzas**: coinciden con `R` y `Q` con un error relativo máximo del 1.13 % y del 2.36 %.
  El error esperado al estimar una varianza con N muestras es ≈ √(2/N) ≈ 1.4 %, así que ambos
  están dentro de lo normal (2.36 % es menos de dos veces ese valor).
- **Término fuera de la diagonal**: el término `Δt·σᵥ² = 4·10⁻⁵` de `R` también aparece en
  `Σ̂_ε` (se incluye en el error relativo del 1.13 %), lo que confirma el acoplamiento entre
  `x` y `v` que introduce `L`: una perturbación de velocidad desplaza también la posición.
- **Independencia de δᵣ y δᵧ**: el término cruzado de `Σ̂_δ` (0.0004) no es exactamente 0,
  pero su correlación es 0.0004 / √(24.66 · 7.6·10⁻⁵) ≈ 0.01 ≈ 1/√N, que es lo que se espera
  por azar con muestras independientes.

Esto valida que `L`, `Σ_η` y `R = L·Σ_η·Lᵀ` son correctos y coherentes entre sí antes de
confiar en el filtro. (Para ver los valores pequeños sin redondear: `format long g` antes de
ejecutar el script.)

## Diferencias con el KF

- **Modelo de estado**: las ecuaciones de movimiento son las mismas (velocidad constante) y en
  este problema `g` sigue siendo lineal, así que `G` es constante y hace el papel de `A`. Las
  diferencias son que el estado incluye ahora la altitud `y`, que **no hay control** (desaparece
  el término `B·u`) y que `R` sale de `L·Σ_η·Lᵀ` en lugar de `B·σ_acc²·Bᵀ`.
- **Modelo de medida**: es el único motivo para usar un EKF. Las medidas polares `(r, γ)` son
  una función **no lineal** del estado:
  - En el KF, `C` era constante (el láser medía la posición directamente). Aquí `H` depende del
    estado y hay que recalcularla en `μ̄` en cada paso.
  - Tanto `r` como `γ` dependen a la vez de `x` y de `y`, así que ninguna medida da una
    variable por separado; y ninguna depende de `v` (columna central de `H` nula).
  - Como `H` cambia con la geometría, la ganancia `K` no converge a un valor constante como
    en el KF.
- **Linealización**: `H` se evalúa en la media a priori `μ̄`. Al principio `μ̄` está muy lejos
  del estado real (500 m en altitud), así que la linealización es peor justo cuando el error es
  mayor, lo que también ralentiza la convergencia inicial.

## Incidencia durante el desarrollo: error en el jacobiano

En la primera versión de `H_jac` se usó `x(2)` (velocidad) en lugar de `x(3)` (altitud) en
`∂r/∂y` y `∂γ/∂x`. La derivación a mano era correcta; el error estaba solo en el código.
Reproduciéndolo con la misma semilla, a los 30 s el error es de unos 3160 m en `x`, 2260 m
en `y` y 105 m/s en `v`, mientras que `Σ` se mantiene pequeña (3σ ≈ 33 m en `x`, 19 m en `y`
y 1.4 m/s en `v`). A partir de los 10 s solo el 2 % de las innovaciones de `r` y ninguna de
`γ` quedan dentro de `3√s`. Es decir, el filtro sigue muy confiado estando cada vez más
equivocado. Es justo lo que el enunciado busca evitar al separar la
derivación analítica de la implementación, y las gráficas de consistencia (errores frente a
3σ, innovaciones frente a 3√s) son las que permiten detectarlo.
