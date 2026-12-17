---
hide:
  - toc
---
# Ejecución

## Construir y lanzar

1. Iniciar Docker y abrir una terminal en la carpeta `sci_practica_final`, donde se encuentra el `Makefile`. En Windows, utilizar **Ubuntu de WSL2**; en Linux y macOS, la terminal del sistema.
2. **Construir la imagen** la primera vez o tras actualizar el código:

    ```bash
    make build
    ```

3. **Lanzar la simulación** desde esa misma terminal:

    ```bash
    make run
    ```
4. Con el contenedor en ejecución, abrir <a href="http://localhost:6080/vnc.html?autoconnect=true&resize=scale" target="_blank" rel="noopener noreferrer"><strong>el simulador MVSim en el navegador (http://localhost:6080/vnc.html?autoconnect=true&resize=scale)</strong></a>

     - Pulsar **Connect** si aparece la bienvenida.
     - La ventana de MVSim se muestra dentro del navegador.

     
5. **Mantener la terminal abierta** durante la práctica.
6. Para **cerrar** el simulador pulsar **Ctrl+C** en la terminal donde se ejecutó `make run`: se detiene y elimina el contenedor.
7. Para **reiniciar** la práctica desde la salida, ejecutar de nuevo `make run`.


## Abrir una terminal del contenedor

1. Con la simulación en ejecución, abrir otra terminal en la carpeta `sci_practica_final`. En Windows, abrir otra terminal de **Ubuntu de WSL2**.
2. Entrar en el contenedor:

    ```bash
    make attach
    ```

3. Comprobar el dominio desde esta terminal del contenedor:

    ```bash
    echo "$ROS_DOMAIN_ID"
    ```

    Debe coincidir con el valor de **`docker/.env`** y el mostrado en `make run`. En esta terminal se ejecutan los comandos de la [guía ROS2](topics.md).

4. Salir de esta terminal sin detener el simulador:

    ```bash
    exit
    ```

## Cambiar el dominio ROS2

1. Editar **`docker/.env`**, dentro de `sci_practica_final`, y guardar
   `ROS_DOMAIN_ID` con el valor de [grupo y puesto](index.md#obtener-y-construir-el-proyecto).
2. Si la simulación está abierta, pulsar **Ctrl+C** en su terminal de
   `make run` para detener y retirar el contenedor anterior.
3. Desde el equipo, volver a lanzarla:

    ```bash
    make run
    ```

    El arranque muestra `ROS_DOMAIN_ID=...` en la terminal. Este valor procede
    de `docker/.env`; un dominio exportado previamente en el terminal del equipo
    no lo sustituye.

4. Abrir de nuevo `make attach` y comprobar el valor con
   `echo "$ROS_DOMAIN_ID"`. Una terminal de un contenedor anterior debe cerrarse
   y abrirse otra vez tras el cambio.
5. Configurar ese mismo dominio en [MATLAB y Simulink](matlab.md#1-preparar-matlab-y-ros2).

## Comprobar la comunicación con ROS2

1. Mantener **`make run` activo** y [preparar MATLAB y Simulink](matlab.md#1-preparar-matlab-y-ros2) con el dominio elegido en la instalación.
2. Ejecutando el script de Matlab `ros2_pub_cmd_vel.m` que esta en la carpeta `matlab/`, se puede probar el envío de órdenes. 
    - Sustituir `XX` por el dominio elegido en la `línea setenv('ROS_DOMAIN_ID', 'XX');`
    - Detener cualquier otro controlador
    - Lanzar el script `ros2_pub_cmd_vel.m` en Matlab.

3. Comprobar después la recepción con la [exploración de sensores](matlab.md#3-explorar-sensores-y-velocidades), sin otros publicadores de órdenes (controladores) activos.

Si ambas pruebas funcionan, continuar con la práctica. En caso contrario, realizar las siguientes comprobaciones.

## Comprobar la red

1. En el laboratorio, conectarse a **AmigobotWIFI**; fuera del laboratorio, utilizar una **red local doméstica**. Evitar eduroam para esta práctica.

<!-- 2. Obtener la **IP del equipo MATLAB**:

    | Sistema | Cómo obtenerla |
    |---|---|
    | **Windows** | Ejecutar `ipconfig` en PowerShell y anotar la dirección **IPv4** del adaptador Wi-Fi o Ethernet activo. |
    | **macOS con OrbStack** | Ejecutar `make attach` y, dentro del contenedor, `getent ahostsv4 host.docker.internal`. Anotar la primera dirección IPv4 mostrada. |

3. Obtener la **IP del simulador** desde la terminal del contenedor:

    ```bash
    hostname -I
    ```

    Si aparecen varias direcciones, elegir la IPv4 de la misma red que la IP del equipo MATLAB.

## Configurar las IP mediante XML

1. Aplicar esta opción **solo si la comunicación automática no funciona**. Editar los archivos incluidos en el repositorio:

    | Archivo | IP que debe introducirse |
    |---|---|
    | `matlab/config/DEFAULT_FASTRTPS_PROFILES.xml` | IP del simulador alcanzable desde MATLAB. |
    | `docker/fastdds.xml` | IP del equipo MATLAB alcanzable desde el simulador. |

    Sustituir `IP_DEL_SIMULADOR` o `IP_DEL_EQUIPO_MATLAB` y retirar los delimitadores  
    
     que rodean el bloque `<builtin>` correspondiente. Utilizar las direcciones de la interfaz accesible desde el otro extremo, **no `127.0.0.1`**. Revisarlas si se cambia de red.

2. Reiniciar MATLAB. Con `matlab/` como carpeta actual, activar el perfil **antes de crear nodos o ejecutar Simulink**:

    ```matlab
    perfil = fullfile(pwd, 'config', 'DEFAULT_FASTRTPS_PROFILES.xml');
    setenv('FASTRTPS_DEFAULT_PROFILES_FILE', perfil);
    setenv('FASTDDS_DEFAULT_PROFILES_FILE', perfil);
    ```

    Estas líneas pueden guardarse en un script y ejecutarse al iniciar cada sesión que necesite el perfil. El archivo permanece en `config/` para que no se cargue automáticamente. Consultar [carga de perfiles XML](https://fast-dds.docs.eprosima.com/en/v2.14.6/fastdds/xml_configuration/xml_configuration.html).

3. Detener el simulador con **Ctrl+C** y ejecutar **`make run`**. Compose monta `docker/fastdds.xml`. -->

Si el problema persiste, consultar las [FAQ](faq.md).

## Gestionar los contenedores

1. Ejecutar estos comandos desde una terminal del equipo, fuera de `make attach`. Ver los contenedores en ejecución:

    ```bash
    docker ps
    ```

2. Ver también los contenedores detenidos:

    ```bash
    docker ps -a
    ```

3. Detener la simulación:

    ```bash
    docker stop sci-practica-final
    ```

4. Eliminar un contenedor detenido:

    ```bash
    docker rm NOMBRE_O_ID
    ```
