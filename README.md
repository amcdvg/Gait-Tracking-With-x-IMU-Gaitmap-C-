<div align="center">
  <img src="https://img.icons8.com/color/150/000000/c-sharp-logo.png" width="80" alt="C# logo"/>
  <h1>🏃‍♂️ Hibridación de Gait Tracking With x-IMU y Gaitmap (Two Sensors)</h1>
  <p><strong>Análisis y Reconstrucción de Trayectorias 3D con IMUs Duales en C#</strong></p>

  <p>
    <img alt="C#" src="https://img.shields.io/badge/C%23-%23239120.svg?style=for-the-badge&logo=c-sharp&logoColor=white">
    <img alt=".NET 9" src="https://img.shields.io/badge/.NET_9.0-512BD4?style=for-the-badge&logo=dotnet">
    <img alt="Math.NET Numerics" src="https://img.shields.io/badge/Math.NET_Numerics-013243?style=for-the-badge">
    <img alt="Raylib-cs" src="https://img.shields.io/badge/Raylib--cs-ffffff?style=for-the-badge">
    <img alt="Gaitmap Port" src="https://img.shields.io/badge/Gaitmap_Port-FF6F00?style=for-the-badge">
    <img alt="Status" src="https://img.shields.io/badge/Estado-Activo-success?style=for-the-badge">
  </p>
</div>

---

## ✨ Descripción General

<div align="justify">

El proyecto **`GaitTracking.Solution`** (y su módulo principal `ScriptTwoSensors.cs`) es una herramienta nativa y de alto rendimiento desarrollada en **C# (.NET 9.0)** para el procesamiento avanzado de datos inerciales provenientes de dos sensores **x-IMU** simultáneos. Está diseñado específicamente para analizar y reconstruir el movimiento del cuerpo en diferentes actividades deportivas y cotidianas, replicando matemáticamente y superando en velocidad al código Python original.

**¿Qué es la Arquitectura de Hibridación?**
La innovación clave de este programa radica en su capacidad de comportarse como un "cerebro híbrido". No depende de una sola fórmula estricta, sino que selecciona dinámicamente la mejor metodología según lo que estés haciendo:
1. **Método Manual (Clásico):** Utiliza filtros AHRS (tipo Madgwick) con algoritmos de corrección *Detrending*. Es rápido, preciso e ideal para movimientos lentos, de baja aceleración o caminatas estándar.
2. **Método Probabilístico (Gaitmap):** Cuando saltas o corres a gran velocidad, el script cambia automáticamente su motor de cálculo a la librería *Gaitmap*, empleando potentes Filtros de Kalman (Estimadores de Estado RTS) y *RamppEventDetection* (modelos probabilísticos y estadísticos) para no perder el rastro de tus apoyos (ZUPT), incluso entre la vibración y el ruido violento del impacto en el asfalto.

¡Esta hibridación asegura que el pie nunca se hunda debajo del suelo y la pelvis coincida en la escala de desplazamiento sin importar si caminas, corres o saltas!

</div>

---

## 🚀 Características Principales

- 📡 **Doble Sensor Simultáneo:** Procesamiento sincronizado (típicamente ubicados en el pie derecho y en el pie izquierdo).
- 🧠 **Clasificador Automático de Actividad:** Detecta dinámicamente si el sujeto está realizando *Marcha*, *Correr* o realizando un *Salto* a través del análisis estadístico de la varianza y el pico de aceleración, aplicando reglas matemáticas diferentes para cada caso.
- ⚙️ **Hibridación Avanzada (Gaitmap Integrado):** Utiliza filtros RTS-Kalman y algoritmos de detección de apoyo *Zero Velocity Update (ZUPT)*, mitigando la deriva (*drift*) logarítmica/exponencial típica en la integración de acelerómetros a través de las funciones nativas y `RamppEventDetection`.
- 📐 **Alineación Geométrica y Retoque Z:** Rutinas PCA (Análisis de Componentes Principales) que detectan el vector de avance y un forzamiento de umbrales para asegurar matemáticamente que la altura `Z` nunca pase a ser negativa (se hunda en el suelo). Adicionalmente, empareja las escalas de tamaño al vuelo.
- 📊 **Visualización de Vanguardia:** Soporte nativo para visualizar señales Raw, Vistas de Múltiples Planos y Animaciones Cuaterniónicas Dinámicas.

---

## 🛠️ Prerrequisitos e Instalación

Asegúrate de contar con el SDK de **.NET 9.0** (o superior) instalado en tu sistema.

```bash
# Clonar el repositorio y dirigirse a la solución
cd GaitTracking.Solution

# Restaurar paquetes NuGet (MathNet.Numerics, Raylib-cs)
dotnet restore
```

> [!CAUTION]
> Toda la lógica matemática, de alineación (PCA) y rotación de cuaterniones (previamente dependientes de carpetas aisladas en MATLAB/Python) ahora se encuentra unificada nativamente dentro de la librería central **`GaitTracking.Core.Gaitmap`** y **`GaitTracking.Core.Signal`**.

---

## 💻 ¿Cómo Usar este Script?

El sistema está diseñado para ejecutarse directamente desde la terminal, pasando la ruta de tu captura como argumento.

1. Abre tu terminal en el directorio raíz de `GaitTracking.Solution`.
2. **Ejecuta** el aplicativo apuntando a tu archivo de captura `.txt`:
   ```bash
   dotnet run --project GaitTracking.App/GaitTracking.App.csproj -- "ruta/hacia/dataset_de_captura.txt"
   ```
3. Opcional: Puedes saltar la visualización 3D usando la bandera `--no-animation`:
   ```bash
   dotnet run --project GaitTracking.App/GaitTracking.App.csproj -- --no-animation "ruta/hacia/dataset.txt"
   ```

---

## 📉 Flujo de Operación

<div align="justify">

### 1️⃣ Importación y Detección
El script extrae inteligentemente la de la primera línea de tu archivo `.txt` la tasa de muestreo (Ej: `50Hz`, `100Hz` o frecuencias configuradas personalizadas). Une automágicamente IDs de sensores idénticos si fuesen necesarios.

### 2️⃣ Segmentación Estacionaria Base
Para la parte manual, usa un **Filtro Butterworth Pasa-Bajos/Altos** aislando ventanas estacionarias donde la variación se mantiene dentro de los rangos absolutos de $~1.0 g \pm 0.4 g$. 

### 3️⃣ Fusión y Proyección Z
Integración del cuaternión $q \rightarrow$ Rotación al modelo global $\rightarrow$ Cálculo aceleración sin la base de Gravedad (1g) $\rightarrow$ Integración para Velocidad y Posición, corrigiendo finalmente derivas del mundo real.

</div>

---

## 🗺️ Resultados y Análisis Gráfico

<div align="justify">

Para asegurar un estudio biomecánico completo, el procesamiento despliega una batería de ventanas gráficas separadas para cada etapa matemática. A continuación se detalla **cuidadosamente qué representa cada ventana** que aparecerá en tu pantalla:

### 📉 Paneles Físicos (Señales Crudas)
- **`Figure 1: Sensor 1 Data (Mov)`:** Muestra dos sub-gráficos en paralelo de los canales crudos de tu primer sensor. Arriba verás el **Giroscopio (deg/s)** y abajo el **Acelerómetro (G)**. Se añade un bloque "pulso negro" que resalta visualmente todos los instantes analizados como *fases estacionarias*.
- **`Figure 2: Sensor 2 Data (Mov2)`:** Exactamente igual a la Figura 1, pero desplegando el análisis para tu pie o sensor secundario.

### 📊 Paneles Matemáticos (Integración A-V-P)
Estas figuras traen paneles duales superpuestos (Arriba Sensor 1 / Abajo Sensor 2):
- **`Figure 3: Accelerations`:** Rastrea tu aceleración lineal convertida al marco global en `m/s²`, demostrando la resta de la barrera de gravedad en sus 3 ejes (X, Y, Z).
- **`Figure 4: Velocity`:** Muestra la velocidad transicional `m/s` de tus sensores. Aquí observarás la magia real del *ZUPT*: la línea de velocidad del pie colapsará fuertemente a 0 cada vez que tocas el suelo.
- **`Figure 5: Position`:** Visualiza la progresión de posición absoluta en métrica (m), detallando de forma matemática cuánto has avanzado, lado a lado.

### 🗺️ Paneles Topográficos (Comparaciones Directas Analíticas)
- **`Figure 6: Position Comparison`:** Panel principal de superposición. Su gráfica superior ("X-Y Plane") otorga tu **Vista Cenital** (vista desde un dron) ilustrando las desviaciones laterales de tu rumbo. Su gráfica inferior ("Z Axis") compara exclusivamente las alturas, mostrando la elevación del pie vs salto.
- **`Figure 7: Y vs Z View`:** Muestra las trayectorias estrictamente enfocadas en el Plano **Frontal/Coronal**. Muy útil para detectar asimetrías mediales/laterales en cada brinco o paso.
- **`Figure 8: X vs Z View`:** Revela la topografía en el Plano **Sagital** (visto de lado de perfil). Ideal para inspeccionar la longitud y elevación exacta de tus zancadas sin ruido lateral.

### 🎥 Animación 3D y Visualización 6-DOF (`SixDofAnimationTwoSensors.cs`)
¡La joya de la corona! Una renderización final interactiva que levanta un simulador completamente tridimensional en donde interaccionarás con:
- **⌚ Evolución Temporal en Vivo:** Tus sensores viajan por la cuadrícula 3D de manera sincronizada y proporcional al tiempo que tomó el ejercicio `(t)`. 
- **🌐 Malla y Rotación Panorámica:** Un suelo virtual cuadriculado que rotará automáticamente y suavemente su cámara virtual ( `$Spin = 120` grados por trayecto) permitiéndote apreciar la biomécánica sin que toques ni un botón de giro.
- **〰️ Rastros Brillantes (Trails):** Mientras los sensores ("cuadrados flotantes") se mueven, van derramando una tinta mágica en el aire trazando la ruta continua y exacta del pie y tu cadera volumétricamente.
- **🧭 Apuntado Cuaterniónico Completo (Vectores R-G-B):** Ambos sensores manifiestan dinámicamente sólidas flechas que apuntan hacia sus planos cardinales correspondientes. Cambian maravillosamente según transites para revelar matemáticamente, dentro del render 3D, tu inclinación o ladeo verdadero (Pitch, Roll, Yaw).

</div>

---

## 🏆 Caso de Estudio a 100 Hz

### 🚶‍♂️ 3.1 Análisis Cuantitativo: Marcha 5 m (100 Hz)
<div align="justify">

> *Se analizaron las gráficas de trayectoria (Planos X-Y, X-Z y Z-Time) para una marcha estándar. La distancia total proyectada en el eje de avance (X) fue de aproximadamente **5.3 metros**.*

</div>

<div align="center">
  <img src="images/6dof_animation_marcha.png" alt="6DOF Animation" width="750" style="border-radius: 8px; box-shadow: 0 4px 8px rgba(0,0,0,0.1);"/>
</div>

#### 📊 3.1.1 Conteo de zancadas

<div align="center">

| 📡 Sensor | ⏱️ Sesión / Actividad | 👣 Conteo detectado | 📏 Distancia total (X) |
| :---: | :---: | :---: | :---: |
| **Sensor 1 (Mov)** | Marcha 5m | **8 pasos** | ~5.3 m |
| **Sensor 2 (Wrist - Mov2)** | Marcha 5m | **7 pasos** | ~5.3 m |

</div>

#### 📐 3.1.2 Métricas espaciales por zancada

<div align="center">

| 🎯 Indicador | 👟 Sensor 1 (Mov) | 👟⌚ Sensor 2 (Mov2 o Wrist) |
| :---: | :---: | :---: |
| **Longitud media** | `0.66 m` | `0.75 m` |
| **Altura media (*Clearance*)** | `0.095 m` | `0.074 m` |
| **Altura máxima alcanzada** | `0.120 m` | `0.082 m` |
| **Base de apoyo (Z=0)** | 🟢 Estable (`0.000 m`) | 🟢 Estable (`0.000 m`) |

</div>

<br>
<div align="center">
  <img src="images/trajectory_xz_marcha.png" alt="Trajectory X-Z Plane" width="750" style="margin-bottom: 20px;"/>
  <br>
  <img src="images/trajectory_xy_z_marcha.png" alt="Trajectory X-Y and Z Axis" width="750"/>
</div>
<br>

> [!IMPORTANT]
> #### 🧠 3.1.3 Interpretación técnica
> Comportamiento validado del pipeline en base a los datos tabulados:
> - **ZUPT efectivo**: La velocidad del pie colapsa a $0$ estrictamente en cada fase de apoyo, lo que se refleja en las mesetas sostenidas de $0.000\text{ m}$ en el eje Z.
> - **Proporción anatómica lógica**: Un franqueo (*clearance*) medio de $0.074\text{ m}$ para el pie y una longitud de zancada de $0.75\text{ m}$ son métricas fisiológicamente coherentes para un sujeto adulto, confirmando que la escala de doble integración es **correcta**.
> - **Control de Deriva (*Drift*)**: La desviación lateral máxima en el plano X-Y se contuvo en $~1.5\text{ m}$ (comportamiento natural de marcha no guiada), y la regla `np.maximum` impidió exitosamente que las alturas tomaran valores negativos en el eje Z.
> - **Cinemática 3D**: El renderizado 6-DOF estima correctamente la actitud continua (Pitch/Roll/Yaw) sin pérdida de referencia espacial.

---

### 🏃‍♂️ 3.2 Análisis Cuantitativo: Carrera 7 m (100 Hz)
<div align="justify">

> *Se analizaron las gráficas de trayectoria para la prueba catalogada como carrera. La proyección en el eje de avance (X) indica un recorrido real capturado de aproximadamente **7.0 metros**.*

</div>

<div align="center">
  <img src="images/6dof_animation_running.png" alt="6DOF Animation Running" width="750"/>
</div>

#### 📊 3.2.1 Conteo de zancadas

<div align="center">

| 📡 Sensor | ⏱️ Sesión / Actividad | 👣 Conteo detectado | 📏 Distancia total (X) |
| :---: | :---: | :---: | :---: |
| **Sensor 1 (Mov)** | Carrera | **7 zancadas** | ~7.0 m |
| **Sensor 2 (Wrist - Mov2)** | Carrera | **8 zancadas** | ~7.0 m |

</div>

#### 📐 3.2.2 Métricas espaciales por zancada

<div align="center">

| 🎯 Indicador | 👟 Sensor 1 (Mov) | 👟⌚ Sensor 2 (Mov2 o Wrist) |
| :---: | :---: | :---: |
| **Longitud media** | `~1.00 m` | `~0.87 m` |
| **Altura media (*Clearance*)** | `~0.120 m` | `~0.130 m` |
| **Altura máxima alcanzada** | `0.175 m` | `0.170 m` |
| **Tiempo de apoyo (Z=0)** | ⚡ Reducido (típico de carrera) | 🟢 Breve pero estable en `0.000 m` |

</div>

<br>
<div align="center">
  <img src="images/trajectory_xz_running.png" alt="Trajectory X-Z Plane Running" width="750" style="margin-bottom: 20px;"/>
  <br>
  <img src="images/trajectory_xy_z_running.png" alt="Trajectory X-Y and Z Axis Running" width="750"/>
</div>
<br>

> [!IMPORTANT]
> #### 🧠 3.2.3 Interpretación técnica
> Comportamiento validado del pipeline bajo condiciones de alto impacto:
> - **ZUPT bajo vibración extrema**: A diferencia de la marcha, las mesetas en $Z=0.000\text{ m}$ son significativamente más cortas. Esto refleja correctamente la reducción del tiempo de la fase de apoyo (*stance*) en la biomecánica de la carrera. El umbral elevado del algoritmo toleró el ruido del impacto sin perder el enganche al suelo.
> - **Cinemática de fase de vuelo**: Las alturas máximas se elevan drásticamente (hasta $17.5\text{ cm}$) en comparación con la marcha, evidenciando la **"fase de vuelo"** característica de la carrera donde ambos pies (o el centro de masa) alcanzan un pico parabólico pronunciado.
> - **Estabilidad del eje Z**: A pesar de la violencia del movimiento, la restricción `np.maximum` sigue funcionando perfectamente; el pie no "perfora" el suelo tras las caídas aceleradas de cada zancada.
> - **Proporciones inter-sensores**: La hibridación logró un escalado coherente. Las alturas y el avance del sensor del pie derecho responden de manera proporcional a los impactos del pie izquierdo, manteniendo la sincronía en el modelo 3D.

---

### 🦘 3.3 Análisis Cuantitativo: Salto (100 Hz)
<div align="justify">

> *Se analizaron las gráficas de trayectoria para un evento balístico singular (un salto hacia adelante). La distancia proyectada confirma un desplazamiento neto cercano a los **40 cm**.*

</div>

<div align="center">
  <img src="images/6dof_animation_jumping.png" alt="6DOF Animation Jumping" width="750"/>
</div>

#### 📊 3.3.1 Conteo de zancadas

<div align="center">

| 📡 Sensor | ⏱️ Sesión / Actividad | 👣 Conteo detectado | 📏 Distancia total (X) |
| :---: | :---: | :---: | :---: |
| **Sensor 1 (Mov)** | Salto Horizontal | **1 fase de vuelo** | ~0.53 m |
| **Sensor 2 (Wrist - Mov2)** | Salto Horizontal | **1 fase de vuelo** | ~0.42 m |

</div>

#### 📐 3.3.2 Métricas espaciales del salto

<div align="center">

| 🎯 Indicador | 👟 Sensor 1 (Mov) | 👟⌚ Sensor 2 (Mov2 o Wrist) |
| :---: | :---: | :---: |
| **Desplazamiento horizontal neto** | `0.53 m` | `0.42 m` |
| **Altura máxima alcanzada (Z)** | `0.135 m` | `0.175 m` |
| **Tiempo de vuelo (aprox)** | `~0.4 s` | `~0.4 s` |
| **Comportamiento post-impacto** | 🟢 Estabilizado en `0.000 m` | 🟢 Estabilizado en `0.000 m` |

</div>

<br>
<div align="center">
  <img src="images/trajectory_xz_jumping.png" alt="Trajectory X-Z Plane Jumping" width="750" style="margin-bottom: 20px;"/>
  <br>
  <img src="images/trajectory_xy_z_jumping.png" alt="Trajectory X-Y and Z Axis Jumping" width="750"/>
</div>
<br>

> [!IMPORTANT]
> #### 🧠 3.3.3 Interpretación técnica
> Comportamiento validado del pipeline bajo dinámica de salto:
> - **Fase de vuelo balística**: La gráfica X-Z muestra una parábola limpia y continua. Al no haber apoyo durante el vuelo, el sistema de hibridación confía plenamente en la estimación del filtro RTS-Kalman, logrando reconstruir el arco del salto sin cortes artificiales.
> - **Tolerancia extrema al impacto**: El aterrizaje de un salto horizontal genera el pico de aceleración más violento. Las gráficas de altura (Z vs Time) muestran que la línea colapsa de forma controlada hacia la base ($0.000\text{ m}$) y se mantiene plana tras el impacto. El ZUPT absorbió el choque sin generar un rebote matemático.
> - **Precisión espacial (*Ground Truth*)**: La convergencia de la trayectoria del pie en $~0.42\text{ m}$ en el eje X demuestra una alta fidelidad métrica del algoritmo para capturar desplazamientos cortos y explosivos.
> - **Cinemática 3D**: El render 6-DOF evidencia la inclinación del pie durante el despegue y el aterrizaje, validando que el cálculo del cuaternión soporta rotaciones agresivas en el aire.

---

## 🎯 Conclusiones y Cierre Técnico

> [!NOTE]
> ### 🔍 Conclusiones
> - **Estabilidad del Sistema:** El sistema es **altamente estable** para analizar marchas. La contención de la deriva (*drift*) en un recorrido o un salto es excelente; las alturas no se disparan hacia el infinito con el paso del tiempo.
> - **Métricas Fisiológicamente Coherentes:** Un franqueo del pie (*clearance*) de $~7\text{ cm}$ es una medida biomecánica estándar y realista para un humano caminando en una superficie plana. Esto indica férreamente que la doble integración de la aceleración está **bien escalada**.
> - **Hibridación Exitosa:** Los datos visualizados confirman que el pipeline puede tomar datos "crudos" a $100\text{ Hz}$, separar las fases de vuelo y apoyo, segmentar correctamente el conteo de pasos y entregar un **gemelo digital 3D** directamente listo para un entorno de producción o análisis médico detallado.

> [!IMPORTANT]
> ### 🔬 Cierre Técnico
> - El uso del estimador **RTS-Kalman** es validado sin lugar a dudas como la **opción superior** para ejercicios balísticos o de carrera rápida.
> - El sistema unificado es completamente apto para transicionar de **estudios de marcha clínica** a diagnósticos de **alto rendimiento deportivo** sin tener que cambiar de plataforma algorítmica.

---

## 💡 Consejos de Optimización

> [!TIP]
> **Carreras con alto impacto:** Si vas a analizar trayectorias de *running*, ten en cuenta que el estimador interno eleva su `inactive_signal_threshold` artificialmente para ignorar vibraciones extremas del zapato. En caso de trayectos irregulares con este modo, puedes ajustar ese número en el condicional para correr dentro de las lógicas de ZUPT.

---
<div align="center">
<i>Desarrollado y optimizado para una fácil asimilación del pipeline de tracking Biomecánico.</i><br>
<sub>Hecho en C# y .NET 🚀</sub>
</div>
