# AA2 — Método del Gradiente: los brazos mecánicos del Dr. Octopus

Simulación física en **Unity 6 (6000.4.9f1)** en la que cuatro brazos mecánicos del
Dr. Octopus persiguen y atrapan a un Spider-Man que se mueve de forma impredecible.
La cinemática inversa se resuelve con **descenso de gradiente** implementado desde
cero con una librería matemática propia.

Autor: Minghao Li
Repositorio: https://github.com/Lym-Ash/AA2-Metodo-del-Gradiente

---

## 1. Cómo ejecutar

1. Abrir el proyecto con Unity **6000.4.9f1**.
2. Abrir la escena `Assets/Scenes/AA2_Brazos.unity`.
3. Pulsar **Play**. No hace falta controlar los brazos: detectan y agarran a
   Spider-Man automáticamente.
4. Vídeo de demostración: `Documentacion/AA2_Demo.mp4` (20 s, 1280x720).
5. Controles:
   - **R**: reinicia la ronda (tiempo, brazos y objetivo).
   - El HUD muestra el tiempo transcurrido y el contador de brazos que han cerrado
     la pinza.
6. Cuando **2 brazos** agarran a Spider-Man aparece `¡ATRAPADO!`. Si pasan 90 s sin
   lograrlo aparece `Se escapó...`.

La escena es completamente procedural y se puede regenerar desde el menú
**AA2 ▸ Crear escena de brazos (FK)**.

---

## 2. Cumplimiento de los requisitos

| Requisito del enunciado | Dónde se cumple |
|---|---|
| IK por **descenso de gradiente** | `Scripts/IK/GradientDescentIK.cs` |
| Cada brazo con múltiples articulaciones (4–7) | 4 brazos de **6 articulaciones** (`Arm/ArmDefinition.cs`) |
| Los brazos **se estiran y se retraen** | La longitud de cada segmento también es variable del descenso de gradiente (0,65×–1,30× su longitud base) |
| Brazos que siguen la posición cambiante del objetivo | `Arm/ArmIKController.cs` (IK cada frame con arranque en caliente) |
| Sin atravesar a Spider-Man | Seguimiento a 0,7 m de la base; al ser sujetado deja de saltar y es arrastrado hacia Doc. Octopus |
| Movimiento suave y evita movimientos bruscos | Muelle-amortiguador por articulación, límites de velocidad (8°/s y 0,11 m/s), suavizado exponencial del objetivo y búsqueda de línea en el solver |
| Mecanismo de agarre realista | Pinza de dos mordazas que se cierra en 0,3 s (`OctopusArm.SetGrip`) y máquina de estados de agarre |
| Movimiento de Spider-Man (balanceo, salto) | `Target/SpiderManTarget.cs`: salta de forma aleatoria (arco de Bézier) dentro de una caja delimitada por 4 barras horizontales que forman un cuadrado en el techo |
| Detección y agarre automáticos | `ArmIKController` detecta distancia y cierra; `Game/GameManager.cs` cuenta los brazos |
| Modelo de Dr. Octopus con al menos 4 brazos | 4 brazos procedurales con tubo continuo; los 4 persiguen y agarran con IK |
| Modelo de Spider-Man (placeholder) | Personaje procedural rojo/azul |
| Entorno básico (almacén) | Suelo, pilares y cajas procedurales |
| Solo librerías propias | Matemática (`Vec3`, `Mat4`, `MathUtil`), FK y Jacobiano propios; sin IK de Unity, sin Animation Rigging, sin plugins |

---

## 3. Arquitectura del código

```
Assets/Scripts/
├── Core/
│   ├── Vec3.cs          Vector 3D propio (sumas, producto escalar/vectorial)
│   ├── Mat4.cs          Matriz rígida 4x4 propia (rotaciones, composición, inversa)
│   └── MathUtil.cs      Clamp, WrapDegrees, Damp, Deg2Rad...
├── Kinematics/
│   └── Pose3.cs         Pose (posición + orientación)
├── IK/
│   └── GradientDescentIK.cs   Solver de descenso de gradiente
├── Arm/
│   ├── ArmDefinition.cs     Longitudes, límites, ejes, grosor
│   ├── OctopusArm.cs        Jerarquía visual + FK propia + pinza (SetGrip)
│   ├── ArmIKController.cs   Seguimiento del objetivo + máquina de agarre
│   └── ArmPoseDemo.cs       Demo antigua de pose (solo FK)
├── Target/
│   └── SpiderManTarget.cs   Objetivo móvil
├── Game/
│   └── GameManager.cs       Reglas, HUD y reinicio
├── Dev/
│   └── DemoCapture.cs     Grabador automático del vídeo (solo con -demoCapture)
└── Editor/
    ├── MathSelfTest.cs      Verificador de la librería matemática
    ├── ArmSceneBuilder.cs   Generador de escena + verificador de FK
    ├── IKSelfTest.cs        Verificador del solver IK
    └── BuildPlayer.cs       Build de Windows para la demo
```

### 3.1 Brazo (`OctopusArm`)

Cada brazo es una cadena de 6 articulaciones con longitudes base decrecientes
(0,45 → 0,22 m) y extensibles entre 0,65× y 1,22×. La articulación 0 gira sobre
el eje **Y** local (guiñada) y las demás sobre **Z**.

La parte visible es un **tubo continuo y afinado** generado por código: anillos
alrededor de la cadena (10 lados, 4 anillos por segmento) que se reconstruyen en
cada cambio de ángulos o longitudes. El radio es estrecho en cada articulación y
abombado en el centro de cada segmento, de modo que se lee como un brazo mecánico
articulado y no como un tubo liso.

Cada método principal:

- `Build()`: crea la base, las bisagras, la pinza y el objeto `Tubo` con su malla.
- `SetAngles(float[])` / `SetLengths(float[])`: recortan a los límites, actualizan
  la jerarquía y regeneran la malla del tubo.
- `UpdateTubeMesh()`: recorre las bisagras y calcula centros, radios y normales de
  cada anillo; la malla se genera a doble cara.
- `ComputeEndEffector(...)`: cinemática directa propia:
  `M = M_padre · M_base · R(eje, θ0) · T(l0) · R(eje, θ1) · T(l1) …`.
- `ComputeEndEffectorFor(angles, lengths)`: FK pura con unos ángulos y longitudes
  dados, sin tocar la jerarquía; es la que usa el solver IK.
- `SetGrip(0..1)`: abre/cierra las dos mordazas de la pinza con interpolación.

### 3.2 Cinemática inversa por descenso de gradiente

Las variables que optimiza el solver son los **6 ángulos y las 6 longitudes** de
cada brazo. La energía es:

```
E(θ, l) = ½‖FK(θ, l) − p_objetivo‖²
        + (λ_l/2) · Σ (l_j − l0_j)²
        + (λ_θ/2) · Σ (θ_j − θ*_j(t))²
```

- El término de longitudes (λ_l = 0,06) atrae cada segmento hacia su longitud base
  cuando no hace falta: el brazo **se estira** al alejarse el objetivo y **se
  retrae** al acercarse.
- El término de postura (λ_θ = 0,25) atrae los ángulos hacia `θ*(t)`, que es la
  pose de reposo más una **onda que recorre el brazo** (amplitud 7°, 2,2 rad/s,
  desfase 0,8 rad por articulación). Así el brazo conserva una curvatura viva en
  vez de quedarse tieso, sin dejar de apuntar al objetivo.

Los gradientes son:

```
∂E/∂θ_j = (FK − p) · ∂FK/∂θ_j + λ_θ (θ_j − θ*_j)
∂E/∂l_j = (FK − p) · ∂FK/∂l_j + λ_l (l_j − l0_j)
```

El Jacobiano se calcula por **diferencias finitas** (ε = 0,01 rad para los ángulos
y 5 mm para las longitudes). La actualización es la del descenso de gradiente:

```
θ_j ← θ_j − α · ∂E/∂θ_j        (α = 0,6 ; paso máximo 12°)
l_j ← l_j − β · ∂E/∂l_j        (β = 0,14 ; paso máximo 6 cm)
```

Detalles que dan estabilidad:

- **Recorte a límites** en cada paso: ángulos ±120°, longitudes 0,65×–1,22× la base.
- **Búsqueda de línea**: si el paso completo no reduce la energía, el paso se
  divide a la mitad hasta 4 veces; si ninguno mejora, se detiene la iteración.
- **Arranque en caliente**: se parte del estado actual y se hacen 8 iteraciones por
  frame, por lo que el brazo sigue al objetivo de forma continua.
- **Suavizado del objetivo** (`Damp` exponencial, 0,2 s) para que los cambios de
  posición no generen tirones.
- **Dinámica de muelle-amortiguador**: la salida del solver no se aplica de golpe;
  cada ángulo y cada longitud persiguen su valor objetivo con un muelle
  (frecuencia 4,5 rad/s, amortiguación 0,75), lo que da aceleración y frenado
  suaves y algo de inercia.
- **Límite de velocidad** tras el muelle: 8°/s por articulación y 0,11 m/s por
  segmento. Es lento a propósito: se ve cómo los brazos persiguen a Spider-Man y
  no lo atrapan de inmediato.

### 3.3 Agarre

### 3.3 Dos modos: seguimiento y agarre

Cada brazo tiene dos comportamientos:

- **Seguimiento** (`followRadius` = 0,7 m): el brazo apunta en la dirección de
  Spider-Man pero se queda a 0,7 m de su base. No entra en el espacio del
  objetivo ni lo atraviesa: la caja de saltos está a más de 1,5 m de cada base.
- **Garra (lanzamiento)**: cuando la distancia base–Spider-Man baja de
  `lungeRange` (1,8 m), el brazo se lanza (límites de velocidad × 3,5) hacia la
  superficie del cuerpo: el punto objetivo es
  `centro + dirección a la base × bodyRadius` (0,3 m), así la pinza queda en el
  lado del brazo y sus mordazas se cierran alrededor del torso. Si otro brazo ya
  lo sujeta, los demás amplían su alcance (× 1,2) para rodearlo también.
- Al iniciar el lanzamiento, Spider-Man pasa a estado **sujeto**: deja de saltar,
  forcejea y es arrastrado lentamente (0,5 m/s) hacia Doc. Octopus; así no vuelve
  a atravesar ningún brazo. Cuando la pinza está a ≤ 0,12 m del punto de agarre,
  se cierra en 0,25 s y el brazo queda `Gripped`.
- Con 2 brazos `Gripped`, `GameManager` lanza la captura final: Spider-Man es
  arrastrado en 0,85 s hasta `(0; 2,1; 0,9)` y aparece `¡ATRAPADO!`.
Al completarse el cierre se marca `Gripped`; `GameManager` cuenta los brazos
agarrados y declara victoria con 2.

### 3.4 Movimiento de Spider-Man

`SpiderManTarget` salta aleatoriamente dentro de una caja situada bajo un
**cuadrado de 4 barras horizontales** en el techo (lado 2,8 m):

- Los límites de salto son x ∈ [−1,0; 1,0], y ∈ [2,0; 3,1], z ∈ [1,6; 2,8]:
  dentro del alcance de los brazos pero lo bastante amplio para que tengan que
  perseguirlo. El cuadrado de barras está centrado en z = 2,2.
- Cada salto dura 0,7 s, sigue una curva de Bézier con altura de arco 0,6 m y
  aterriza en un punto sorteado a al menos 0,85 m del anterior. La pausa al caer
  es muy corta (0,05–0,2 s), así que Spider-Man casi nunca se queda quieto.
- El destino y el momento del siguiente salto son aleatorios, de modo que los
  brazos tienen que perseguir un objetivo impredecible todo el tiempo.
- Estados: **libre** (salta), **sujeto** (un brazo ya lo tiene: forcejea en el
  sitio) y **capturado** (arrastre de 0,85 s hasta `holdPoint`). Al reiniciar (R)
  vuelve a libre desde `startPoint`.

---

## 4. Decisiones de diseño

1. **Librería matemática propia** (`Vec3`, `Mat4`) reutilizada y adaptada de AA1:
   el enunciado exige usar librerías propias y no paquetes de IK.
2. **Articulación 0 de guiñada**: sin ella el brazo sería plano y no podría
   perseguir objetivos 3D. Con 1 guiñada + 5 bisagras hay 6 grados de libertad
   para 3 coordenadas de posición.
3. **4 brazos con objetivos desplazados** alrededor de Spider-Man: evita que los
   cuatro converjan al mismo punto y cumple el requisito de "al menos 2 brazos".
4. **Sin física rígida**: el movimiento es cinemático (IK + velocidad articular
   limitada). No se usan Rigidbody ni colisiones, lo que evita inestabilidad y
   mantiene el control determinista.
5. **Escena generada por código** desde el editor: la escena se puede reconstruir
   y verificar automáticamente; los materiales también se crean por código.
6. **Verificadores automáticos** (`MathSelfTest`, `IKSelfTest`, verificación de
   FK en `ArmSceneBuilder`) para comprobar resultados sin depender de mirar la
   pantalla.
7. **La extensión es otra variable del IK**: cada segmento ajusta su longitud con
   el mismo descenso de gradiente (con regularización hacia la longitud base), en
   lugar de escalar el brazo entero. Así el estiramiento es local y creíble.
8. **Salto aleatorio dentro de un cuadrado de 4 barras**: el enunciado permite
   que Spider-Man se balancee o salte. Se eligió salto aleatorio dentro de un
   área acotada por cuatro barras horizontales (que forman un cuadrado en el
   techo), para que el objetivo sea impredecible pero alcanzable.
9. **Cuatro brazos activos**: el enunciado pide al menos 4 brazos en el modelo y
   que dos o más persigan. Aquí los 4 usan IK y cada uno ataca desde su propia
   dirección (desplazamiento 3D desde el objetivo hacia su base), de modo que no
   se cruzan. La velocidad está limitada a propósito (8°/s y 0,11 m/s) para
   que la persecución dure varios segundos.
10. **Tubo continuo con perfil de segmentos**: la apariencia de brazo mecánico se
    obtiene con una malla procedural (anillos) regenerada cada frame a partir de
    las bisagras, estrecha en las articulaciones y abombada en el centro de cada
    segmento. Las articulaciones no se ven como "cuentas" y solo la pinza lleva el
    acento naranja emisivo.
11. **Movimiento con vida**: muelle-amortiguador por articulación y una onda de
    postura dentro de la energía del IK evitan que el brazo se mueva como una
    barra rígida y le dan un pequeño seguimiento (inercia) al perseguir el objetivo.

---

## 5. Verificación automática

Resultados obtenidos con los verificadores del proyecto (menú **AA2** o
`Unity.exe -batchmode -nographics -quit -projectPath <proyecto> -executeMethod <método>`):

| Verificador | Método | Resultado |
|---|---|---|
| Librería matemática | `AA2.EditorTools.MathSelfTest.Run` | **1325 comprobaciones, 0 fallos** (rotaciones, composición, cuaterniones, inversa rígida) |
| FK de los brazos | `AA2.EditorTools.ArmSceneBuilder.BuildAndSave` | 4 brazos, 6 articulaciones, 4 controladores IK activos, error pinza **0,00000** en los 4 |
| Solver IK (ángulos + longitudes) | `AA2.EditorTools.IKSelfTest.Run` | **40/40 objetivos** aleatorios alcanzados, error máximo **0,092 m**, medio **0,012 m**, 0 violaciones de límites; rango de extensión usado: **[−0,35, +0,22]** |

---
