# Módulos

Funciones de MATLAB del sistema de control del monoplaza. La mejora de este proyecto está en el **estimador de estado**; los parámetros adicionales necesarios para su funcionamiento se han añadido al final de `parametros.m`.

| Archivo | Función | Cambios |
|---|---|---|
| [`parametros.m`](parametros.m) | Script que crea la estructura `p` con los parámetros del vehículo, sensores, controladores y simulación. | Añadidos al final los parámetros adicionales necesarios para el UKF y el umbral NIS. |
| [`sensores.m`](sensores.m) | Simula la IMU (aceleración y velocidad de guiñada con ruido y sesgo) y el GPS (intermitente, con ruido y posible caída). | Idéntico al original. |
| [`estimadorEstado.m`](estimadorEstado.m) | **Estimador UKF** con el sesgo del giroscopio como estado y rechazo de medidas GPS por umbral NIS. | Módulo modificado por completo, sustituye la implementación original basada en EKF |
| [`controlLongitudinal.m`](controlLongitudinal.m) | Control de velocidad y ACC, con saturación de fuerza y limitación de *jerk*. | Idéntico al original. |
| [`controlLateral.m`](controlLateral.m) | Seguimiento de trayectoria mediante *Pure Pursuit*. | Idéntico al original. |
| [`frenadoEmergencia.m`](frenadoEmergencia.m) | Frenado de emergencia según el tiempo hasta colisión (TTC). | Idéntico al original. |
| [`pasoDinamico.m`](pasoDinamico.m) | Modelo de bicicleta del vehículo con límite de adherencia; calcula el estado en el siguiente paso. | Idéntico al original. |

## Para simular

Incluir los archivos en el directorio de simulación y llamarlos en el archivo de simulación (eliminando funciones locales equivalentes si hay), o copiando y pegando la parte adicional de `parametros.m` (a añadir al final de la declaración de parámetros en el archivo de simulación) y el contenido completo de `estimadorEstado.m` (para reemplazar la función local correspondiente en el archivo de simulación)


## Pruebas

Los archivos con los que se han probado y comparado los estimadores, así como el estimador original y otras variantes, están en [`archivos-de-pruebas/`](archivos-de-pruebas).
