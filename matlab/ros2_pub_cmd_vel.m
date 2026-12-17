% Clear all workspace variables and close figures
clear all
close all

% Configuracion ROS_DOMAIN_ID y RED
setenv('ROS_DOMAIN_ID', 'XX');  %Sustituir XX por el dominio elegido
setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET');
setenv('ROS_LOCALHOST_ONLY', '0'); % '0' para red local , '1' para localhost

% 1. Crear el nodo de ROS 2
nodo = ros2node('/matlab_teleop');

% 2. Crear el publicador para el tópico /r0/cmd_vel
pub = ros2publisher(nodo, '/r0/cmd_vel', 'geometry_msgs/Twist');

% 3. Crear la estructura del mensaje Twist
msg = ros2message(pub);

% 4. Asignar velocidades (ejemplo: avanzar a 0.5 m/s y girar a 0.2 rad/s)
msg.linear.x = 0.5;   % Velocidad lineal hacia adelante (m/s)
msg.angular.z = 0.2;  % Velocidad angular de giro (rad/s)

% 5. Publicar el mensaje
send(pub, msg);
