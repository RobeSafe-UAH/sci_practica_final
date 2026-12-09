---
hide:
  - toc
---

# Despliege Multimáquina (Arquitectura Distribuida)


Para poder trabajar con un despliege Multimáquina (Arquitectura Distribuida) debemos configurar la red:

   - Red de WSL en modo **mirrored**
   
   - Configurar **Firewall** en ambas máquinas.
   
   - Configurar la red a la que se está conectado como **"Red Privada"**

   - Configurar las **IPs** en el docker y en Matlab

## Red WSL en Modo Mirrored.


1. **Windows 11 y WSL en modo `mirrored`.**

Se configura a través de la aplicación "WSL settings"  -->  Funciones de Red / Modo de Red     

Si WSL no puede acceder a la IP del host (Windows) o de otras máquinas, revisar que se haya configurado bien: `%UserProfile%\.wslconfig` y añadir estas opciones conservando las demás existentes, sin duplicar secciones:

   ```ini
   [wsl2]
   networkingMode=mirrored

   [experimental]
   hostAddressLoopback=true
   ```


`mirrored` requiere Windows 11 22H2 o posterior. `hostAddressLoopback` es experimental y permite usar las direcciones IPv4 del host desde WSL en ese modo. El archivo afecta a todas las distribuciones WSL2. Consultar la [configuración de Microsoft](https://learn.microsoft.com/en-us/windows/wsl/wsl-config#experimental-settings).
    
    
Después de cambiar `.wslconfig`, guardar el trabajo, cerrar Docker y ejecutar **`wsl --shutdown`** en PowerShell. Este comando detiene todas las distribuciones WSL. Volver a abrir WSL y Docker, lanzar **`make run`** y repetir las pruebas.


## Configurar Firewall 

- Desactivar **Firewall** en la máquina que lanza el simulador (docker) 
- Tener añadida la aplicación **"libmwros2server.exe"** en las exepciones del firewall de la maquina que ejecuta Matlab.
   
En windows se debe desactivar el firewall en la red local (Redes Privadas).

## Configurar la red como "Red Privada" 

En Windows: Configuración  / Red e Internet / Wifi / Propiedades de "NOMBRE RED" --> Tipo de perfil de red:  Seleccionar "Red privada"  

## Configurar IPs en Docker y en Matlab

### Docker
  
  Añadir la IP del host (Windows,  MacOs) en el archivo .env:
  
  - En el caso de Mac es la Ip dentro de la red de Orbstack

   ```ini
   ROS_STATIC_PEERS=192.168.139.3     
   ```

### Matlab
  
   ```matlab
   ROS_DOMAIN_ID = 42;                   % ROS_DOMAIN_ID de cada pareja
   ROS_STATIC_PEERS = '192.168.139.2';   % IP del docker / Robot Real
   ROS_DISCOVERY_RANGE = 'SUBNET';       

   setenv('ROS_DOMAIN_ID', num2str(ROS_DOMAIN_ID)); 
   setenv('ROS_STATIC_PEERS', ROS_STATIC_PEERS); 
   setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', ROS_DISCOVERY_RANGE); 
   ```
