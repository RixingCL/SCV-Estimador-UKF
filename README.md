# Proyecto final SCV: Implementación de estimador con UKF y rechazo de medidas anómalas de GPS

[![Licencia: MIT](https://img.shields.io/badge/Licencia-MIT-yellow.svg)](LICENSE)
[![Galería de resultados](https://img.shields.io/badge/Galer%C3%ADa-ver%20online-blue)](https://rixingcl.github.io/SCV-Estimador-UKF/)

Este repositorio contiene el proyecto final de la asignatura de Sistemas de Control de Vehículos, impartida en el Grado de Ingeniería Electrónica, Robótica y Mecatrónica en la Universidad de Málaga, curso 2026-2027.

El objetivo del proyecto es, tomando como base el sistema de control de un monoplaza de Formula Student Driverless, implementar mejoras a elección del estudiante en uno o varios módulos de dicho sistema. En este caso, se ha optado por mejorar el **módulo estimador** del sistema.

## Índice

- [Mejoras implementadas](#mejoras-implementadas)
- [Esquema del sistema](#esquema-del-sistema)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Arrancando motores](#arrancando-motores)
- [Cómo citar](#cómo-citar)
- [Licencia](#licencia)

## Mejoras implementadas

- Implementación de un **filtro UKF** como mejora respecto al EKF en robustez.
- Aproximación del **sesgo del giroscopio** como estado dentro del filtro, para mejorar la estimación y reducir la deriva.
- Implementación de un **umbral NIS** para el rechazo de medidas anómalas del GPS.

## Esquema del sistema

<p align="center">
  <img src="diagrama.svg" alt="Diagrama de bloques: sensores, estimador, control longitudinal, control lateral, frenado de emergencia y modelo dinámico" width="100%">
</p>

En la imagen superior se muestra un esquema de los módulos que componen el sistema de control dado. El módulo elegido y modificado en este proyecto es el **estimador**, remarcado en rojo.

## Estructura del repositorio

El repositorio se organiza en cuatro carpetas:

| Carpeta | Contenido |
|---|---|
| [`módulos/`](módulos) | La carpeta principal: contiene la implementación y los archivos de pruebas. |
| [`prácticas-base/`](prácticas-base) | Prácticas resueltas realizadas durante la asignatura, que incluyen el modelo base del que se ha partido. Estos archivos han sido proporcionados por el profesor de la asignatura, David Rodríguez Martínez. |
| [`galería/`](galería) | Imágenes y gráficas con los resultados de las pruebas realizadas durante el desarrollo del proyecto. |
| [`memoria/`](memoria) | [Memoria del proyecto (PDF)](memoria/memoria-proyecto.pdf), que explica con mayor detalle el desarrollo del proyecto y su fundamento teórico. |

Los resultados de la galería también se pueden consultar y filtrar en la **[página web del proyecto](https://rixingcl.github.io/SCV-Estimador-UKF/)**.

## Arrancando motores

Para simular el modelo, basta con colocar las funciones de [`módulos/`](módulos) en el mismo directorio de MATLAB en el que se vaya a realizar la simulación y llamarlas.

Si ya se dispone de un archivo de simulación con el modelo base original, solo cambian dos cosas: el **módulo estimador** y los **parámetros**, que se han ampliado con los datos que necesita el nuevo estimador. El resto de parámetros y módulos son idénticos a los originales de las prácticas, así que, si ya se tienen, no es necesario hacer nada con ellos.

- **Estimador:** se sustituye la función `estimadorEstado()` por el contenido de [`estimadorEstado.m`](módulos/estimadorEstado.m). Debe incluirse el contenido **completo**, ya que muchas de las tareas de la nueva función se realizan en subfunciones.
- **Parámetros:** se puede sustituir la sección de parámetros de la simulación por el contenido de [`parametros.m`](módulos/parametros.m), ejecutar ese script con `parametros`, o copiar únicamente su parte final, donde están los parámetros nuevos.

### Pasos para un archivo de simulación autocontenido

1. Abrir `parametros.m` y copiar la parte final, que contiene los nuevos parámetros (a partir de la línea 60).
2. Pegar los nuevos parámetros debajo de los parámetros originales del archivo de simulación.
3. Incorporar el nuevo estimador de **una** de estas dos formas:

   | Opción A: como archivo aparte | Opción B: dentro de la simulación |
   |---|---|
   | Añadir `estimadorEstado.m` al directorio donde se ejecute la simulación. | Abrir `estimadorEstado.m` y copiar su contenido completo. |
   | Eliminar la función local del estimador original en el archivo de simulación. | Reemplazar la función local del estimador original por el contenido copiado. |

## Cómo citar

Si utilizas este trabajo, puedes citarlo así.

En formato IEEE:

> R. Chen Lin, *Proyecto final SCV: Implementación de estimador con UKF y rechazo de medidas anómalas de GPS*. (Versión 1.0.0), GitHub, 2026. [En línea]. Disponible en: https://github.com/RixingCL/SCV-Estimador-UKF

En formato APA:

> Chen Lin, R. (2026). *Proyecto final SCV: Implementación de estimador con UKF y rechazo de medidas anómalas de GPS* (Versión 1.0.0) [Software]. GitHub. https://github.com/RixingCL/SCV-Estimador-UKF

En formato BibTeX:

```bibtex
@software{chenlin2026ukf,
  author  = {Chen Lin, Rixing},
  title   = {Proyecto final SCV: Implementación de estimador con UKF y rechazo de medidas anómalas de GPS},
  year    = {2026},
  version = {1.0.0},
  url     = {https://github.com/RixingCL/SCV-Estimador-UKF}
}
```

## Licencia

Este repositorio está bajo licencia MIT. Consulta el archivo [LICENSE](LICENSE) para más detalles.

La licencia no cubre el material de [`prácticas-base/`](prácticas-base) proporcionado por el profesorado.
