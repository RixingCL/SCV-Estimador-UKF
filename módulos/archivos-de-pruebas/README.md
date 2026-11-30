# Archivos de pruebas

Simulaciones para comparar el UKF implementado con el EKF original y con un UKF sin estimación de sesgo.

| Archivo | Contenido |
|---|---|
| `testbench.mlx` | Script principal: simula los tres estimadores, muestra métricas y genera las gráficas. |
| [`estimadorEstado_old.m`](estimadorEstado_old.m) | EKF original, usado como referencia. |
| [`estimadorEstado_nobias.m`](estimadorEstado_nobias.m) | UKF con rechazo NIS que no estima el sesgo; resta un valor constante (`p.ukf.gyro_bias_cte`). |
| [`generarPista_TEST.m`](generarPista_TEST.m) | Genera las pistas de prueba y sus conos. |

Requiere MATLAB R2025a o posterior (el script usa `theme`).


## Opciones del escenario

| Variable | Efecto |
|---|---|
| `pista` | Circuito: `'p5'` (gota), `'trebol'` o `'eses'` (recta y curvas). |
| `p.gyro_bias` | Sesgo real del giroscopio, en rad/s. |
| `p.gps_corte` | Intervalo sin GPS, en segundos. Por ejemplo, `[15 20]` es una caída de entre el segundo 15 y el segundo 20 de la simulación. |
| `p.ukf.gyro_bias_cte` | Sesgo constante que resta el UKF sin estimación: `0` para no corregirlo, o el valor calibrado. |

## Resultados

Para cada estimador se muestran el error de posición y de rumbo y la desviación lateral respecto al centro de la pista. Para las dos variantes UKF se muestran además las medidas GPS rechazadas y el NIS medio.
