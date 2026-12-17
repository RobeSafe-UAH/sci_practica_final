---
hide:
  - toc
---
# FAQ

## Problema al crear el docker:

###  Mac (Apple Silicon)

Compose v5.5 con buildx 0.37, construyen las imágenes mediante buildx bake.
En docker/compose.yaml el contexto de build es context: .., es decir, una carpeta por encima del propio compose.yaml.
Por seguridad, bake no deja leer carpetas fuera de la del fichero compose sin permiso explícito. Por eso pide --allow=fs.read=... y se para.
Hay que lanzar el build quitando esa comprobación solo para este comando:


Añadir en el Dockerfile, en la parte ENV:

    BUILDX_BAKE_ENTITLEMENTS_FS=0 

Construir la imagen de nuevo:

    make build



## Problemas de Conexión

### Windows 11

#### Comprobar la configuración de ROS Toolbox 

Comprobar que en ROS Toolbox Setting está seleccionado el Middleware 'rmw_fastrtps_cpp'. 

Esta configuración se encuentra en Matlab: HOME / Setting / ROS Toolbox Setting, como en la imagen:

<div class="ROS_Toolbox_Settings-figure" markdown="1">

![Configuración de ROS_Toolbox en Matlab.](assets/ROS_Toolbox_Settings.png)

</div>


<br>

#### Comprobar que la configuración de red "Modo de red" de WSL Settigns esta en "NAT"

Al cambiarse de red, en algunos casos se cambia el "Modo de Red" a mirrored automáticamente --> Se debe cambiar a "NAT"

<br>

#### Si se tiene instalado **Docker Desktop**, hay que cerrarlo para evitar conflictos con Docker Engine en Ubuntu (WSL2).

1. En Docker Desktop, ir a Settings / General y **desmarcar** **"Start Docker Desktop when you sign in to your computer"**.
2. En Docker Desktop, ir a Settings / Resources / WSL Integration y **desmarcar** **"Enable integration with my default WSL distro"**
3. Hacer clic con el botón derecho en el icono de Docker de la barra de tareas y seleccionar **Quit Docker Desktop**.
4. Volver a lanzar el simulador con `make run` desde la carpeta del proyecto.

<br>

#### Si tras desactivar las opciones de Docker Desktop anteriores sigue sin funcionar, o si da el siguiente error:

        /sci_practica_final$ make run
        [+] up 1/1
        ✘ Container sci-practica-final Error response from daemon: No such image: sci-practica-final:jazzy                 0.1s
        Error response from daemon: No such image: sci-practica-final:jazzy
        WARN[0000] Warning: No resource found to remove for project "sci-practica-final".
        make: *** [Makefile:30: run] Error 1

Reiniciar Docker desde la terminal de Ubuntu (WSL2). Tener en cuenta que se pueden detener otros contenedores en ejecución.

    sudo systemctl stop docker.service docker.socket
    sudo systemctl start docker.service docker.socket
    docker ps

Si `docker ps` muestra la tabla de contenedores, aunque esté vacía, volver a ejecutar `make run` desde la carpeta del proyecto.

<br>

#### Comprobar que el adaptador de red virtual (vEthernet) está activado:

1. Abrir la Configuración (Win + I) /  Red e Internet.
2. Baja hasta el final y haz clic en Configuración de red avanzada.
3. En la lista de adaptadores de red, busca vEthernet (WSL).
4. A la derecha verás un botón que dice Habilitar o Deshabilitar según su estado actual; solo tienes que pulsarlo.

<br>


#### Error "Transport stopped" en Matlab:

Se deben borrar manualmente los archivos de memoria compartida

Información obtenida de la ayuda de Matlab (https://es.mathworks.com/help/ros/ug/troubleshoot-ros-2-discovery-issues-in-virtual-environments.html?utm_source=chatgpt.com)

##### Clean Up Shared Memory Files Manually


1. In the MATLAB command window, run the following command to clear resources:

        clear all;

2. Navigate to the following path:

        C:\ProgramData\eprosima\fastrtps_interprocess

3. Delete all contents inside this folder.

4. In the MATLAB command window, run the following command to clear resources and avoid conflicts:

        clear all;




### Mac

Definir la IP del Mac en a red del OrbStank en docker/.env


    ROS_STATIC_PEERS=192.168.139.3 

<br>

### Mac - Si Matlab no lee los topics (macOS):

Comprobar si Matlab puede acceder a la red local:

   ```matlab
   u = udpport("datagram");
   write(u, uint8('hola'), "uint8", "192.168.139.2", 17914);
   ```

Si da el error 'No route to host' quiere decir que Matlab no puede acceder a la red local. Posibles Causas:


   - Posible Causa 1.- Comprobar que Matlab tiene los permisos activados en "Seguridad y Privacidad" si están desactivado, actívarlo y probar.

   - Posible Causa 2.- Si está activado, probar a desactivarlo (con Matlab cerrado) y activar de nuevo los permisos --> probar Matlab

   - Posible Cuasa 3.- Si aún asi tampoco conecta, abrir Matlab desde terminal

    /Applications/MATLAB_R2025a.app/bin/matlab -desktop &

  Y volver a probar.

<br>

## En arquitectura distribuida (Multimátiquina) Alternativas si persiste el problema 

1. **Peers estáticos.** Como alternativa, dejar comentados los bloques `<builtin>` de los XML e introducir en `docker/.env` la IP alcanzable del equipo MATLAB:

    ```ini
    ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
    ROS_STATIC_PEERS=IP_DEL_EQUIPO_MATLAB
    ```

    Para el caso de macOS con OrbStack, consultar el [apartado de conexión](#problemas-de-conexion).

    Reiniciar MATLAB y el simulador. Antes de crear nodos en MATLAB, indicar la IP del simulador:

    ```matlab
    setenv('ROS_STATIC_PEERS', 'IP_DEL_SIMULADOR');
    ```

2. **Windows 11 y WSL en modo `mirrored`.** Si WSL no puede acceder a la IP del propio Windows, revisar `%UserProfile%\.wslconfig` y añadir estas opciones conservando las demás existentes, sin duplicar secciones:

    ```ini
    [wsl2]
    networkingMode=mirrored

    [experimental]
    hostAddressLoopback=true
    ```

    `mirrored` requiere Windows 11 22H2 o posterior. `hostAddressLoopback` es experimental y permite usar las direcciones IPv4 del host desde WSL en ese modo. El archivo afecta a todas las distribuciones WSL2. Consultar la [configuración de Microsoft](https://learn.microsoft.com/en-us/windows/wsl/wsl-config#experimental-settings).

    Después de cambiar `.wslconfig`, guardar el trabajo, cerrar Docker y ejecutar **`wsl --shutdown`** en PowerShell. Este comando detiene todas las distribuciones WSL. Volver a abrir WSL y Docker, lanzar **`make run`** y repetir las pruebas.

## Comprobar los topics

## Comportamientos erráticos del Simulador

Si el simulador tiene algún comportamiento errático, lo más probable es que se esté ejecutando **otro simulador en la misma red local con el mismo ROS_DOMAIN_ID**

Por ejemplo, si se ejecuta el sensores.m, empieza a moverse nuestro simulador, pero en un momento dado, nos da el mensaje "Colisión: movimiento bloqueado. Reinicie la simulación" y nuestro robot no está colisionando, quiere decir que hay otro simulador que si ha colisionado.

Comprobar que se soluciona, probando un ROS_DOMAIN_ID con un numero alto (menor de 150) y que sea fuera del rango de los asignados para cada grupo en la sección "Obtener y construir el proyecto"
