# Análisis ejercicio 1

## Simulación inicial

### KF_sigma_ref

Se puede ver un círculo grande azul arriba a la derecha (en (20, 20)), este es el inicio, ya que como la matriz de covarianza inicial es simétrica con los elementos de fuera de la diagonal 0, nos quiere decir que no hay correlación entre la velocidad y la posición y la incertidumbre es muy grande.

Observamos que a lo largo de la ejecución la incertidumbre se va reduciendo, con curiosidades como la elipse naranja, que al ser de los primeros momentos de la ejecución y el robot no haberse movido prácticamente, baja mucho la incertidumbre de la posición y muy poco la de la velocidad.

Al final vemos cómo la incertidumbre se estabiliza y se sigue desplazando a la derecha, por el movimiento continuo del robot.

Además de encogerse, la elipse pasa de ser recta a estar inclinada hacia arriba a la derecha, lo que indica correlación positiva entre posición y velocidad.

### KF_p_ref

En esta gráfica observamos la posición e innovación.

Podemos observar cómo al inicio, la estimación empieza en 20, mientras que el robot está en la posición 1 realmente; bueno, esto se debe a que nosotros le hemos indicado eso en el estado inicial estimado, pero vemos cómo rápidamente se corrige.

En cuanto al error, vemos cómo al principio tanto el error estimado como la innovación (r) empiezan en 19 y -19 (ya que estado inicial = 1m) respectivamente, debido al estado inicial, pero vemos que rápidamente el error estimado converge en el margen de ±3σₚ.

### KF_v_ref

En esta gráfica observamos la velocidad y su error.

En esta ocurre lo mismo que en la anterior: al ser el estado inicial 20m/s, la velocidad estimada inicia en 20m/s y el error en 19m/s, por ser la velocidad inicial 1m/s.

Pero a diferencia de la posición, esta se corrige más lenta, por lo comentado en el KF_sigma_ref, ya que una fuente de información como es el láser no nos proporciona la velocidad de forma directa y tardamos más en corregir. Pero tras ello, se mantiene dentro del margen de ±3σᵥ (en una gaussiana bien calibrada se espera que en torno al 99.73% de los errores queden dentro de ±3σ), por lo que el filtro también es consistente en velocidad.

### KF_k_ref

Tras el pico inicial por el mal estado inicial, casi todos los valores quedan por debajo de la banda 3√s, confirmando que la innovación es consistente.

En la segunda gráfica, vemos cómo la ganancia de posición (kₚ) al inicio es altísima (cerca de 1), debido a que le introducimos una incertidumbre inicial alta y el sistema se fía mucho del láser, pero se estabiliza rápidamente. En cuanto a la velocidad, al estar al principio no correlacionadas, empieza en 0, pero al mínimo movimiento esto cambia y al ser la incertidumbre muy alta aumenta rápidamente, hasta que se estabiliza.

## Increased initial estimation error (μ₀ = [100; 100]):

Al subir el error inicial de 20 a 100 (dejando igual Σ₀, R y Q), vemos que el filtro sigue convergiendo sin problema al estado real, tanto en posición como en velocidad.

Comparado con el caso inicial:
  - Al principio el pico de error y de innovación es mucho más grande (empiezan cerca de 99 y |r| ≈ 100), y como Σ₀ no la hemos subido, en los primeros instantes hay más puntos de |r| por encima de 3√s y cuesta un poco más meterse en el margen de ±3σ. Igual que antes, la posición cae casi al momento y la velocidad tarda algo más.
  - Como en el KF lineal ni las ganancias K ni las covarianzas dependen de μ₀, son exactamente iguales que en el caso inicial. Al tener que corregir un error 5 veces mayor con las mismas ganancias, tarda un pelín más en converger (unos 1.5–2 s frente a 1–1.5 s), pero sigue siendo muy rápido.
  - Pasados unos 2 s el comportamiento ya es igual al caso de referencia: mismas ganancias, mismas bandas y mismo tamaño de elipses (si parecen más aplastadas es solo por la escala del eje Y hasta 100). En sigma se ve muy bien: el círculo inicial sale súper desplazado en (100, 100), pero enseguida baja a la misma trayectoria y acaba igual.


# Result analysis: onboard range finder

## Accuracy vs. Noise (Bias-Variance Trade-off):

Podemos observar en las gráficas que con 0.1 obtenemos mucha más precisión, pero a cambio de meter bastante ruido.

Esto lo podemos ver en las gráficas de posición y, sobre todo, de velocidad, donde con 0.1 la convergencia es casi instantánea, pero vemos cómo oscila bastante, mientras que en la de 50 tarda mucho en converger, pero lo hace de forma muy suave.

Estos dos casos los podemos dar por hechos porque:
  - En el primero, al asumir que tiene muy poco ruido en el láser, se fía mucho de él, lo que conlleva que corrija demasiado.
  - En el segundo, al asumir que tiene mucho ruido, el sistema no tiene casi en cuenta el láser, por lo que tarda demasiado en corregir.

Esto lo podemos ver en la gráfica de los pesos de K, donde en el primero tenemos un valor aproximado de kp = 0.4 y en el segundo de 0.03, mientras que en el caso inicial es de alrededor de 0.15.

## Filter Consistency:

Podemos observar en las gráficas que con 0.1 tenemos un resultado con demasiada confianza y con 50, con demasiado poca.

Esto lo podemos ver en varias gráficas:
  - Con 0.1:
    - En la gráfica de la covarianza de la innovación, vemos que cuando asume muy poco ruido, la línea de 3√s está prácticamente en 0 y sobresalen muchos círculos por encima.
    - En las gráficas de posición y velocidad, vemos que las líneas de ±3σₚ y ±3σᵥ están demasiado juntas, lo que provoca que muchas veces el error real se salga del margen.

  - Con 50:
    - En la gráfica de la covarianza de la innovación, la línea de 3√s tiene un valor superelevado, de 150, y la |r| siempre se queda por debajo.
    - En las gráficas de posición y velocidad, las líneas de ±3σₚ y ±3σᵥ están demasiado separadas, lo que refleja la falta de confianza, y vemos que los valores estimados tardan en converger, pero lo hacen de forma suave, aunque en un principio el error llega a ser incluso mayor.

Por último, vemos esto de forma visual en la gráfica de sigma, donde con 0.1 tenemos elipses diminutas, dando a entender que no hay prácticamente incertidumbre, mientras con 50 es todo lo contrario.

## Covariance Ellipse Analysis:

Observando la gráfica de sigma:
  - Con 50 obtenemos un resultado mucho menos ruidoso, esto se puede ver gracias a que las elipses siguen una trayectoria y se podría decir que sus centros se "alinean", mientras que con 0.1 las elipses van dando saltos irregulares.

  - Con 50 tenemos una correlación mucho más fuerte, esto se ve ya que las elipses están mucho más alargadas, finas e inclinadas (se parece más a una recta que a un círculo); esto se debe a que como el sistema no se fía prácticamente nada del láser, el error de velocidad va de la mano del error de posición. Mientras que con 0.1 obtenemos elipses mucho más pequeñas y poco alargadas, teniendo muy poca correlación.


# Result analysis: onboard accelerometer

Antes de analizar, me gustaría puntualizar que en este caso estamos modificando el ruido del control, que afecta a R = B·σ_acc²·Bᵀ. Al contrario que en el caso anterior, donde Q estaba en el denominador de Kk y tanto subirlo como bajarlo cambiaba muchísimo las gráficas, aquí R solo se suma en la predicción de la covarianza (Σ̄ₖ = A·Σₖ₋₁·Aᵀ + R) y además ya es muy pequeña de por sí por llevar dt = 0.1. Por eso, subirlo a 50 genera un cambio enorme, mientras que bajarlo a 0.001 a simple vista parece casi igual al caso inicial, aunque con el paso del tiempo sí que se empiezan a notar diferencias importantes.

## Smoothness vs. Drift (Bias-Variance Trade-off):

Podemos observar en las gráficas que con 0.001 obtenemos una velocidad estimada mucho más suave, pero con una ligera deriva (entre los segundos 2 y 8 queda algo por debajo de la real), mientras que con 50 sigue la tendencia real sin deriva, pero oscila muchísimo con picos de ruido muy grandes.

Esto se explica porque:
  - Con 0.001, al asumir que el acelerómetro casi no tiene ruido, el sistema se fía demasiado de la predicción y deja de corregir con el láser, acumulando el error real del acelerómetro.
  - Con 50, al asumir muchísimo ruido en el acelerómetro, se apoya casi solo en el láser; como este solo mide posición y es ruidoso, al estimar la velocidad a partir de él ese ruido se amplifica mucho.

Esto se confirma en las ganancias de K: con 0.001 tanto kp como kv caen casi a 0 (a diferencia del caso inicial, donde se estabilizan en torno a 0.15 y 0.1), mientras que con 50 se mantienen muy altas, alrededor de kp = 0.62 y kv = 3.

En posición la diferencia apenas se nota porque el láser la mide directamente y ambos casos se ajustan bien a la real.

## Filter Consistency:

Podemos observar en las gráficas que con 0.001 tenemos un resultado con demasiada confianza y con 50, con demasiado poca.

Esto lo podemos ver en varias gráficas:
  - Con 0.001:
    - En la gráfica de velocidad, vemos que las líneas de ±3σᵥ se juntan casi hasta 0, haciendo que el error real se salga del margen entre los segundos 2 y 8.
    - En la gráfica de la covarianza de la innovación, la línea de 3√s baja hasta unos 3 y varios círculos de |r| sobresalen por encima.
  - Con 50:
    - En la gráfica de velocidad, las líneas de ±3σᵥ están súper separadas (en ±20 m/s), muy lejos del error real, lo que muestra esa falta de confianza.
    - En la gráfica de la covarianza de la innovación, la línea de 3√s sube hasta casi 5 y la |r| se queda siempre por debajo.

En posición pasa algo parecido pero se nota menos, y por último lo vemos de forma visual en la gráfica de sigma, donde con 0.001 las elipses se hacen cada vez más pequeñas (como si apenas hubiera incertidumbre), mientras que con 50 son gigantes en vertical.

## Covariance Ellipse Analysis:

Observando la gráfica de sigma:
  - Con 0.001 vemos que el filtro cree tener muy poca incertidumbre, ya que las elipses se van haciendo cada vez más pequeñas, y además el resultado es muy suave porque sus centros se alinean siguiendo una trayectoria limpia. En cambio, con 50 las elipses son enormes y muy estiradas en vertical (estrechas en posición, que el láser mide directamente, pero gigantes en velocidad porque al no fiarse del acelerómetro tiene que inferirla del láser), y sus centros van dando saltos arriba y abajo por todo el ruido en velocidad.

  - En cuanto a la correlación, con 0.001 las elipses están claramente inclinadas hacia arriba a la derecha, mostrando una correlación positiva fuerte entre posición y velocidad, ya que al fiarse casi solo del acelerómetro/modelo de movimiento ambos errores van de la mano. Con 50, las elipses quedan casi verticales (solo un poco inclinadas), indicando menos correlación, porque el láser va fijando la posición mientras la incertidumbre se dispara sobre todo en la velocidad.


# Closing Analysis Questions

## 1. Monte Carlo

Para ejecutar la misma simulación cientos o miles de veces con valores de ruidos aleatorios distintos y poder sacar estadísticas más reales.

## 2. Diferencia entre mundo real (mod_RW) y KF onboard (mod_OB) con los errores

En mod_RW los errores son aleatorios pero el sistema los conoce, mientras que en mod_OB el sistema los desconoce y trata de sacar un valor de forma estadística/probabilística.

## 3. ¿Por qué hay R en el KF si en el mundo real no hay ruido en la transición?

En mod_RW suponemos que los motores son perfectos y por eso a xₖ no le metemos ruido directo, pero a la medición del acelerómetro (uₖ) sí. Al usar ese acelerómetro ruidoso en la predicción del estado, su error acaba entrando como ruido de proceso, y para reflejarlo hace falta R.

## 4. ¿Por qué R = B·σ_acc²·Bᵀ?

Porque el acelerómetro devuelve un solo valor (aceleración) mientras nuestro estado tiene dos (posición y velocidad). Al entrar ese error en la predicción multiplicado por B = [dt²/2; dt], propagar su varianza como B·σ_acc²·Bᵀ la convierte en una matriz 2×2 con la varianza de posición y velocidad en la diagonal, y fuera de la diagonal refleja la correlación entre ambos errores (ya que los dos vienen del mismo error del acelerómetro).

## 5. ¿Cuál es el estimador óptimo?

El inicial, ya que se ve en las gráficas que, frente a los otros casos (que o meten muchísimo ruido, o tienen deriva, o se vuelven inconsistentes), este consigue el mejor equilibrio entre suavidad y precisión, sin deriva y manteniendo los errores dentro de ±3σ y |r| dentro de 3√s.


