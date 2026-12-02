/*
  iris_app.h — Iris Pick · lógica propia de la STM32 (en B1.3: eco de líneas).
  main.c solo llama a estas dos funciones (dentro de los bloques USER CODE).
*/
#ifndef IRIS_APP_H
#define IRIS_APP_H

void iris_iniciar(void);   // USER CODE BEGIN 2  (después de los MX_..._Init)
void iris_ciclo(void);     // USER CODE BEGIN 3  (dentro del while(1))

#endif
