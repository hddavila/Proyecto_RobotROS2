# Datos de prueba de la cámara del vehículo

Dos conjuntos independientes con las mismas 40 poses × 3 mundos de iluminación (120 cuadros cada uno). **Solo locales: no se versionan por ahora.**

| Carpeta | Cámara | Estado |
|---|---|---|
| `camara_original/` | Genérica del entorno base: 0,15 m, 30°, HFOV de 60° | Referencia; no se modifica |
| `camara_propuesta/` | Aprobada en la Fase 2: 0,40 m, 49°, HFOV de 85° | Cámara actual del `model.sdf` |

Cada carpeta contiene `metadatos.csv` (rutas de los PNG relativas a la propia carpeta), un `LEEME.md` con las condiciones de captura y una subcarpeta por mundo. Las herramientas que los generan y validan están en `../herramientas/`.
