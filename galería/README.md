# Galería

Gráficas de las pruebas del proyecto. [Ver y filtrar online](https://rixingcl.github.io/SCV-Estimador-UKF/).

| Parte del nombre | Significado |
|---|---|
| `compara_` | Comparación de trayectorias |
| `EKF_`, `UKF_` | EKF y UKF implementado |
| `UKFn_`, `UKFc_` | UKF sin sesgo y con sesgo constante calibrado |
| `pos`, `psi`, `run` | Error de posición, error de rumbo y trayectoria en circuito |
| `eses`, `p5`, `trebol` | Circuito de recta y curvas, de gota y de trébol |
| `std`, `5s`, `10s` | Sin caída de GPS, caída de 5 s y de 10 s |

En los archivos `compara_`, el sufijo `_5` o `_10` indica la duración de la caída de GPS.

Cada prueba aparece dos veces: con la matriz Q original y con la Q ajustada (sufijo `_Qn` al final del nombre).
