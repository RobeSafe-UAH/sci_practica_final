---
hide:
  - toc
---
# FAQ

## Problemas al crear el docker:

###  Mac (Apple Silicon)

Compose v5.5 con buildx 0.37, que construyen las imágenes mediante buildx bake.
En docker/compose.yaml el contexto de build es context: .., es decir, una carpeta por encima del propio compose.yaml.
Por seguridad, bake no deja leer carpetas fuera de la del fichero compose sin permiso explícito. Por eso pide --allow=fs.read=... y se para.
Hay que lanzar el build quitando esa comprobación solo para este comando:


Añadir en el Dockerfile, en la parte ENV:

    BUILDX_BAKE_ENTITLEMENTS_FS=0 

Construir la imagen de nuevo:

    make build



## Problemas de Conexión

### Mac (Apple Silicon)


Definir la IP del Mac en a red del OrbStank en docker/.env


    ROS_STATIC_PEERS=192.168.139.3 




## Comprobar los topics


