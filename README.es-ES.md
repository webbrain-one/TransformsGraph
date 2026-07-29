

![Build status](https://github.com/aalbaali/TransformsGraph/actions/workflows/test.yaml/badge.svg)

# TransformsGraph
Una estructura de datos de grafo acíclico dirigido en C++ para almacenar transformaciones entre sistemas de referencia.

Esto es similar al [paquete tf2 de ROS](http://wiki.ros.org/tf2), pero este paquete es agnóstico a ROS y es menos complejo.

# Contenido

<!-- vim-markdown-toc GFM -->

* [Requisitos](#requirements)
* [Uso](#usage)
    * [Tipos requeridos](#required-types)
    * [Número máximo de frames](#maximum-number-of-frames)
    * [Uso de `enum` para `Frame`](#using-enum-for-frame)
* [Almacenamiento de transformaciones](#transforms-storage)
    * [Grafos Mermaid](#mermaid-graphs)
* [Instalación](#installation)
* [Preguntas frecuentes](#faq)

<!-- vim-markdown-toc -->

# Requisitos
La biblioteca funciona en C++11 y no requiere dependencias externas.
Sin embargo, algunos de los ejemplos requieren dependencias adicionales:
- Eigen 3.3 (opcional)
- [Sophus](https://github.com/strasdat/Sophus), versión `1.22.10` (opcional)

# Uso
Se proporciona documentación de alto nivel en esta sección.
Consulte [`transforms_graph.h`](include/transforms_graph/transforms_graph.h) para obtener más documentación.

## Tipos requeridos
El `TransformsGraph` requiere dos parámetros de plantilla:
1. Tipo `Transform`. Este es el tipo que almacena las transformaciones en sí (es decir, poses). Este tipo debe tener lo siguiente definido:
    - Un constructor predeterminado que establezca la transformación en la transformación identidad.
    - Un operador de multiplicación `*` válido (es decir, `T1 = T2 * T2`).
    - Un método `Transform inverse() const` válido (es decir, `T1.inverse() * T1` debe devolver una transformación identidad). Alternativamente, se puede inyectar/pasar una función `Transform inverse(Transform)` al `TransformsGraph` en su construcción.
    - Un operador de flujo de salida `<<` (es decir, `std::cout << T`).
2. Tipo `Frame` (predeterminado a `char`). Este es el tipo que mantiene un registro de los frames. El tipo debe tener lo siguiente definido:
    - Operador de comparación mayor que `>` (es decir, `frame_i > frame_j`).
    - Un operador de flujo de salida `<<` (es decir, `std::cout << T`).
3. Objeto de función `Inv` (predeterminado a `Transform::inverse`). El objeto de función se pasa en el constructor.

Las clases de [Sophus](https://github.com/strasdat/Sophus) (p. ej., `Sophus::SE2d`) y [Eigen](https://eigen.tuxfamily.org/dox/group__TutorialGeometry.html) (p. ej., `Eigen::Affine2d`) ya cumplen con los requisitos de `Transform`, excepto por el requisito del operador de flujo de salida `<<`.

Consulte la carpeta de ejemplos para ver ejemplos de los tipos `Transform` y `Frame`.

## Número máximo de frames
El `TransformsGraph` requiere el número máximo de frames que se espera que estén en el objeto.
El valor predeterminado está establecido en `100`.

## Uso de `enum` para `Frame`
El tipo `Frame` puede utilizar muchos tipos integrados sin necesidad de ninguna modificación (p. ej., `char`, `int`, `size_t`).
Sin embargo, usar `enum` o `enum class` es una buena idea, ya que el usuario obtendrá errores en tiempo de compilación al intentar agregar o recuperar transformaciones o frames con frames "desconocidos" o no definidos.

Aquí hay un ejemplo de uso de `enum class` para `Frame`:
```c++
enum class Frame { MAP, ODOM, BASE_LINK, CAMERA, FRONT_LIDAR };
std::ostream& operator<<(std::ostream& os, const Frame& frame) {
  return os << static_cast<int>(frame);
}

int main() {
  tg::TransformsGraph<Pose, Frame> transforms;
  transforms.InsertTransform(Frame::MAP, Frame::ODOM, Pose({1, 2}, 0.0));
  transforms.InsertTransform(Frame::BASE_LINK, Frame::CAMERA, Pose({0.5, 0.0}, 0.0));
  transforms.InsertTransform(Frame::BASE_LINK, Frame::FRONT_LIDAR, Pose({2, 1}, M_PI_4));
}
```

# Almacenamiento de transformaciones
Las transformaciones se almacenan en el grafo de transformaciones de una manera específica para garantizar la unicidad.
Específicamente, la transformación se almacena como `T_a_b`, donde `a` es menor que `b`.

Esto tiene un pequeño efecto secundario: la transformación podría almacenarse de una manera diferente a la que proporcionó el usuario.
Por ejemplo, si el usuario ejecuta
```c++
tg::TransformsGraph<Transform> transforms;
transforms.InsertTransform('b', 'a', Transform(M_PI_4, {0, 0}));
```
Entonces, dado que `'b' > 'a'`, la transformación se invierte y se almacena como `T_a_b = Transform(M_PI_4, {0, 0}).inverse()`.
Cuando el usuario solicita la transformación `T_b_a`, esta se calcula usando `T_b_a = T_a_b.inverse()` y se devuelve al usuario.

Desde el punto de vista del usuario, todo parece normal, pero esta decisión de diseño tiene algunos efectos secundarios y algunas posibles soluciones:
- Operación de inversión costosa: si el usuario proporciona la transformación `T_b_a` y sigue solicitando `T_b_a`, entonces `T_a_b.inverse()` se llama en segundo plano. Esto puede ser preocupante si el método `inverse()` es costoso.
- Visualización de grafo posiblemente confusa: El usuario puede almacenar `T_b_a`, que se guardará como `T_a_b`, y por lo tanto se visualizará como `T_a_b` al usar los [grafos Mermaid](#mermaid-graphs). Esto puede llevar a ciertas confusiones.

## Grafos Mermaid
La biblioteca está equipada con una función que genera [grafos Mermaid](https://mermaid.js.org/) que pueden visualizarse [en línea](https://mermaid-js.github.io/mermaid-live-editor/) o en archivos Markdown insertándolos en un bloque de código con el identificador de lenguaje `mermaid`.

Tenga en cuenta que el grafo visualiza el grafo *almacenado*, que puede ser ligeramente diferente a cómo el usuario lo construyó.
Consulte la sección [Almacenamiento de transformaciones](#transforms-storage) para obtener detalles adicionales al respecto.

Tomando la salida del ejemplo [Sophus example](examples/sophus_pose_example.cpp)
```c++
transforms.InsertTransform(Frame::A, Frame::B, Transform(M_PI_4, {0, 0}));
transforms.InsertTransform(Frame::A, Frame::C, Transform(M_PI_2, {0, 0}));
transforms.InsertTransform(Frame::B, Frame::D, Transform(0, {1, 2}));
transforms.InsertTransform(Frame::E, Frame::F, Transform(-M_PI_4, {3, 4}));
std::cout << transforms.GetMermaidGraph() << std::endl;
```
y envolverlo en un bloque de código Markdown con el identificador de lenguaje `mermaid`, produce el siguiente diagrama de flujo.

```mermaid
graph TD
  F
  E
  E --> F
  D
  C
  B
  B --> D
  A
  A --> C
  A --> B
```

De forma predeterminada, las aristas no se mostrarán.
Sin embargo, las aristas (es decir, las transformaciones) pueden mostrarse pasando `true` a `GetMermaidGraph`.
La salida se vería como la siguiente.
```mermaid
graph TD
  F
  E
  E --> | x: 3, y: 4, theta: -0.785398 | F
  D
  C
  B
  B --> | x: 1, y: 2, theta: 0 | D
  A
  A --> | x: 0, y: 0, theta: 1.5708 | C
  A --> | x: 0, y: 0, theta: 0.785398 | B
```

Además, la función `GetMermaidGraph` toma una función unaria que recibe un frame y devuelve una cadena.
Esta función puede usarse para anular los nombres de los frames en el grafo.
Por ejemplo,
```C++
std::unordered_map<Frame, std::string> frame_names = {{Frame::MAP, "Map"},
                                                        {Frame::ODOM, "Odom"},
                                                        {Frame::BASE_LINK, "Baselink"},
                                                        {Frame::CAMERA, "Camera"},
                                                        {Frame::FRONT_LIDAR, "Front_lidar"}};
const auto get_frame_names = [&frame_names](Frame frame) { return frame_names[frame]; };
std::cout << transforms.GetMermaidGraph(get_frame_names) << std::endl;
```
produce
```mermaid
graph TD
  Rear_lidar
  Front_lidar
  Front_lidar --> Rear_lidar
  Camera
  Baselink
  Odom
  Odom --> Camera
  Map
  Map --> Baselink
  Map --> Odom
```

Las transformaciones también pueden visualizarse para esta opción pasando `true` como segundo argumento a `GetMermaidGraph`.

# Instalación
Esta es una biblioteca solo de encabezados.
Se puede usar incluyendo directamente `include/transforms_graph/transforms_graph.h` en su carpeta, o se puede instalar en su sistema ejecutando lo siguiente desde la raíz de este repositorio.
```bash
cmake -S . --build build
cmake --build build
sudo cmake --install build
```

# Preguntas frecuentes
- ¿Por qué usar un grafo en lugar de un árbol o un bosque?
    - Si el usuario decide agregar una transformación entre las hojas de dos árboles desconectados, uno de los árboles necesitaría invertirse para mantener la estructura de datos como un árbol. Sin embargo, mantener la estructura de datos como un grafo evita esta molestia.
- ¿Por qué usar un [grafo acíclico dirigido (DAG)](https://en.wikipedia.org/wiki/Directed_acyclic_graph)?
    - Obtener transformaciones entre dos frames no adyacentes requiere encadenar múltiples transformaciones. Por lo tanto, si la estructura de datos permite ciclos, de repente hay múltiples formas de obtener una transformación. Es decir, el sistema está *sobredeterminado*. Para evitar tener dicha estructura de datos, un grafo acíclico dirigido hace el truco, ya que evita tener rutas redundantes.
- ¿Cuáles son las diferencias con el [paquete tf2 de ROS](http://wiki.ros.org/tf2) y cuándo debería usar uno sobre el otro?
    - En comparación con `tf2`, este paquete es agnóstico a ROS y Catkin
    - El `TransformsGraph` es una estructura de datos simple y no realiza ningún procesamiento en el frame, como interpolación, extrapolación, etc.
    - El `TransformsGraph` es invariante en el tiempo y no almacena marcas de tiempo de forma nativa. El usuario puede optar por incluir marcas de tiempo en el objeto `Transform` pasado, pero corresponde al usuario gestionar las marcas de tiempo.
