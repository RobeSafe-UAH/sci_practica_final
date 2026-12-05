---
hide:
  - toc
---

# Despliege Multimáquina (Arquitectura Distribuida)


## Red en Modo Mirrored.

Para poder trabajar con un despliege Multimáquina (Arquitectura Distribuida) debemos poner configurar la red:
- WSL en modo mirrored
- Cambiar las IPs en Matlab


1. **Windows 11 y WSL en modo `mirrored`.** Si WSL no puede acceder a la IP del propio Windows, revisar `%UserProfile%\.wslconfig` y añadir estas opciones conservando las demás existentes, sin duplicar secciones:

    ```ini
    [wsl2]
    networkingMode=mirrored

    [experimental]
    hostAddressLoopback=true
    ```

    `mirrored` requiere Windows 11 22H2 o posterior. `hostAddressLoopback` es experimental y permite usar las direcciones IPv4 del host desde WSL en ese modo. El archivo afecta a todas las distribuciones WSL2. Consultar la [configuración de Microsoft](https://learn.microsoft.com/en-us/windows/wsl/wsl-config#experimental-settings).

    Después de cambiar `.wslconfig`, guardar el trabajo, cerrar Docker y ejecutar **`wsl --shutdown`** en PowerShell. Este comando detiene todas las distribuciones WSL. Volver a abrir WSL y Docker, lanzar **`make run`** y repetir las pruebas.
