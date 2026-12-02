@echo off
REM Iris Pick - lanza el broker Mosquitto para la red del hotspot (tarea T1.1.2).
REM Doble clic o desde la terminal:  tools\iniciar_broker.bat
REM Deja esta ventana abierta mientras trabajas: si se cierra, el broker se apaga.
title Broker MQTT Iris Pick
echo ==============================================================
echo  Broker MQTT Iris Pick  (puerto 1883, todas las redes)
echo  IP(s) de esta PC  -^>  la del Wi-Fi del hotspot va en secretos.h
echo ==============================================================
ipconfig | findstr /i "IPv4"
echo.
echo  Para cerrar el broker: Ctrl+C en esta ventana.
echo ==============================================================
mosquitto -c "%~dp0mosquitto_lan.conf" -v
echo.
echo El broker se detuvo. Si dice "Address already in use", hay otro Mosquitto corriendo
echo (servicio de Windows u otra ventana). Cierralo y vuelve a intentar.
pause
