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
5. Controles: **R** reinicia la ronda (tiempo, brazos y objetivo).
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
| Los brazos **se estiran y se retraen** | Escala proporcional a la distancia base–objetivo (0,65×–1,2× la longitud base), con límite de velocidad |
| Brazos que siguen la posición cambiante del objetivo | `Arm/ArmIKController.cs` (IK cada frame, 8 iteraciones) |
| Sin atravesar a Spider-Man | Seguimiento a 0,7 m de la base; al ser sujetado deja de saltar y es arrastrado hacia Doc. Octopus |
| Movimiento suave y evita movimientos bruscos | Límites de velocidad (8°/s y 0,11 m/s) y suavizado exponencial del objetivo (`Damp`) |
| Mecanismo de agarre realista | Pinza de dos mordazas que se cierra en 0,2 s (`OctopusArm.SetGrip`) y máquina de estados de agarre |
| Movimiento de Spider-Man (balanceo, salto) | `Target/SpiderManTarget.cs`: salta de forma aleatoria (arco parabólico: `Lerp` + `sin(πt)`) dentro de una caja delimitada por 4 barras horizontales que forman un cuadrado en el techo |
| Detección y agarre automáticos | `ArmIKController` detecta distancia y cierra; `Game/GameManager.cs` cuenta los brazos |
| Modelo de Dr. Octopus con al menos 4 brazos | 4 brazos procedurales con tubo continuo; los 4 persiguen y agarran con IK |
| Modelo de Spider-Man (placeholder) | Personaje procedural rojo/azul |
| Entorno básico (almacén) | Suelo, pilares y cajas procedurales |
| Solo librerías propias | Matemática (`Vec3`, `Mat4`, `MathUtil`), FK y derivadas numéricas propias; sin IK de Unity, sin Animation Rigging, sin plugins |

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
│   └── GameManager.cs       Reglas, mensaje final y reinicio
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

El solver optimiza los **6 ángulos** de cada brazo. El error es la distancia entre
la pinza y el objetivo:

```
E(θ) = ½ · ‖FK(θ) − p_objetivo‖²
```

Para cada articulación se prueba un pequeño giro (ε = 0,01 rad), se mide cuánto se
mueve la pinza y se obtiene la derivada
`∂E/∂θ_j = (FK − p) · ∂FK/∂θ_j` sin matrices especiales. La actualización es el
descenso de gradiente con paso fijo:

```
θ_j ← θ_j − α · ∂E/∂θ_j        (α = 0,3 ; paso máximo 6°)
```

Se recorta siempre a ±120° y se hacen 8 iteraciones por frame (300 en el
verificador) partiendo de los ángulos actuales. No hay búsqueda de línea ni
términos de regularización: con un paso máximo pequeño la convergencia es estable.

### Estiramiento

La longitud no es una variable del solver. El brazo mide la distancia entre su
base y el punto al que quiere llegar, la convierte en una escala (0,65×–1,2× la
longitud base) y mueve las 6 longitudes hacia esa escala con un límite de
velocidad (0,11 m/s por segmento): se estira cuando el objetivo está lejos y se
encoge cuando está cerca.

### Suavizado

- El objetivo pasa por un `Damp` exponencial (0,12 s) para no dar tirones.
- Tras el solver, cada ángulo se mueve hacia su valor con `MoveTowards` (8°/s;
  ×7 durante el lanzamiento).

### 3.3 Dos modos: seguimiento y agarre

Cada brazo tiene dos comportamientos:

- **Seguimiento** (`followRadius` = 0,7 m): el brazo apunta en la dirección de
  Spider-Man pero se queda a 0,7 m de su base. No entra en el espacio del
  objetivo ni lo atraviesa: la caja de saltos está a más de 1,5 m de cada base.
- **Garra (lanzamiento)**: cuando la distancia base–Spider-Man baja de
  `lungeRange` (1,8 m), el brazo se lanza (límites de velocidad × 7) hacia la
  superficie del cuerpo: el punto objetivo es
  `centro + dirección a la base × bodyRadius` (0,3 m), así la pinza queda en el
  lado del brazo y sus mordazas se cierran alrededor del torso. Si otro brazo ya
  lo sujeta, los demás amplían su alcance (× 1,2) para rodearlo también.
- Mientras el brazo se lanza, Spider-Man **sigue saltando**. Cuando la pinza toca
  el cuerpo (≤ 0,16 m del punto de agarre), empieza a cerrarse en 0,2 s y en ese
  momento avisa a Spider-Man (`SetHeld(true)`): pasa a estado **sujeto**, deja de
  saltar, forcejea y es arrastrado lentamente (0,5 m/s) hacia Doc. Octopus. Al
  terminar el cierre el brazo queda `Gripped`. Si el cierre se interrumpe, la
  pinza se reabre y el brazo lo reintenta.
- Con 2 brazos `Gripped`, `GameManager` lanza la captura final: Spider-Man es
  arrastrado en 0,85 s hasta `(0; 2,1; 0,9)` y aparece `¡ATRAPADO!`.

### 3.4 Movimiento de Spider-Man

`SpiderManTarget` salta aleatoriamente dentro de una caja situada bajo un
**cuadrado de 4 barras horizontales** en el techo (lado 2,8 m):

- Los límites de salto son x ∈ [−1,0; 1,0], y ∈ [2,0; 3,1], z ∈ [1,6; 2,8]:
  dentro del alcance de los brazos pero lo bastante amplio para que tengan que
  perseguirlo. El cuadrado de barras está centrado en z = 2,2.
- Cada salto dura 0,75 s, sigue un arco parabólico simple (`Lerp` entre origen y
  destino más `sin(πt)` × 0,6 m hacia arriba) y aterriza en un punto sorteado a al
  menos 0,85 m del anterior. La pausa al caer es muy corta (0,1–0,25 s).
- El destino y el momento del siguiente salto son aleatorios, de modo que los
  brazos tienen que perseguir un objetivo impredecible todo el tiempo.
- Estados: **libre** (salta), **sujeto** (cuando un brazo completa el cierre de la
  pinza sobre su cuerpo: forcejea en el sitio) y **capturado** (arrastre de 0,85 s
  hasta `holdPoint`). Al reiniciar (R) vuelve a libre desde `startPoint`.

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
7. **Extensión proporcional a la distancia**: la escala de las longitudes
   (0,65×–1,2×) sale de la distancia base–objetivo y se mueve con un límite de
   velocidad; el descenso de gradiente solo resuelve los ángulos.
8. **Salto aleatorio dentro de un cuadrado de 4 barras**: el enunciado permite
   que Spider-Man se balancee o salte. Se eligió salto aleatorio dentro de un
   área acotada por cuatro barras horizontales (que forman un cuadrado en el
   techo), para que el objetivo sea impredecible pero alcanzable.
9. **Cuatro brazos activos**: el enunciado pide al menos 4 brazos en el modelo y
   que dos o más persigan. Aquí los 4 usan IK y apuntan en la dirección de
   Spider-Man; cada uno se lanza desde su lado cuando entra en su alcance. La
   velocidad está limitada a propósito (8°/s y 0,11 m/s) para que la persecución
   dure varios segundos.
10. **Tubo continuo con perfil de segmentos**: la apariencia de brazo mecánico se
    obtiene con una malla procedural (anillos) regenerada cada frame a partir de
    las bisagras, estrecha en las articulaciones y abombada en el centro de cada
    segmento. Las articulaciones no se ven como "cuentas" y solo la pinza lleva el
    acento naranja emisivo.
11. **Seguimiento a distancia y agarre al contacto**: en seguimiento el brazo solo
    apunta a 0,7 m de su base; cuando Spider-Man entra en el rango de 1,8 m, se
    lanza hacia su cuerpo y solo cuando la pinza toca el cuerpo (≤ 0,16 m) empieza
    a cerrarse y lo sujeta.

---

## 5. Verificación automática

Resultados obtenidos con los verificadores del proyecto (menú **AA2** o
`Unity.exe -batchmode -nographics -quit -projectPath <proyecto> -executeMethod <método>`):

| Verificador | Método | Resultado |
|---|---|---|
| Librería matemática | `AA2.EditorTools.MathSelfTest.Run` | **1325 comprobaciones, 0 fallos** (rotaciones, composición, cuaterniones, inversa rígida) |
| FK de los brazos | `AA2.EditorTools.ArmSceneBuilder.BuildAndSave` | 4 brazos, 6 articulaciones, 4 controladores IK activos, error pinza **0,00000** en los 4 |
| Solver IK (ángulos) | `AA2.EditorTools.IKSelfTest.Run` | **40/40 objetivos** aleatorios alcanzados, error máximo **0,115 m**, medio **0,027 m**, 0 violaciones de límites |

---
