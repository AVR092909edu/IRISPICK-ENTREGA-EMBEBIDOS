## Electrónica

* **Condensador electrolítico 2200 µF 16 V**, Ø 13 mm, paso 5 mm — **pedir 2** 

  * Alternativa: 2200 µF 25 V, o 1500–3300 µF de 16–25 V. El diámetro debe ser **13 mm o menos** y el paso de 5 mm.
* **Condensador electrolítico 470 µF 16 V**, Ø 8 mm, paso 3,5 mm — **pedir 3** 

  * Alternativa: 470 µF 25 V, o 330–680 µF de 16 V. El diámetro debe ser **8 mm o menos**.
* **Condensador electrolítico 100 µF 16 V**, Ø 6,3 mm, paso 2,5 mm — **pedir 2** (usa 1: C4)

  * Alternativa: 100 µF 25 V, o 47–220 µF de 16 V. El diámetro debe ser 6,3 mm o menos.
* **Condensador cerámico 100 nF (código 104)**, paso 5 mm — **pedir 3** (usa 1: C8)

  * Alternativa: multicapa (MLCC) 100 nF 50 V, o poliéster 100 nF.
* **Diodo Schottky 1N5819** (1 A, 40 V) — **pedir 4** (usa 2: D1, D2)

  * Alternativa: 1N5817, 1N5818, SB140, SR140 o SR160.
  * Último recurso: 1N4007. Baja más voltaje (0,7 V), así que el buck de 5 V tendría que subir a 5,5 V.
  * El 1N5822 no sirve: es más grueso y no entra en el agujero.
* **Resistencia 1 kΩ 1/4 W** — **pedir 5** (usa 2: R1, R5)

  * Alternativa para R5 (la del LED): cualquier valor entre 680 Ω y 2,2 kΩ.
  * No pidas de 1/2 W: son más largas y no caben en el paso de 7,62 mm.
* **Resistencia 2 kΩ 1/4 W** — **pedir 5** (usa 1: R2)

  * Alternativa: 2,2 kΩ (da 3,4 V, sirve) o 1,8 kΩ (da 3,2 V, sirve).
* **LED verde 3 mm** — **pedir 2** (usa 1: L5)

  * Alternativa: un LED de 3 mm de cualquier color, o uno de 5 mm (también entra).
* **Bornera de 2 polos, paso 5,08 mm** (KF301-2P o DG301) — **pedir 3** (usa 2: entradas de 5 V y 6 V)

  * Alternativa: bornera de paso 5,0 mm (KF128-2P), que también entra.
  * Si no hay borneras, se pueden soldar los cables directamente.
* **Regleta (espadín) de pines macho 1 × 40, paso 2,54 mm** — **pedir 2** (usa 34 pines: 7 × 3 de servos, bomba y válvula, 4 HC-SR04, 4 TCS34725, 3 consola, 2 JP1)

  * Alternativa: varias regletas más cortas que sumen 40 pines o más.
* **Jumper (capuchón) 2,54 mm** — **pedir 3** (usa 1: JP1)
* **Regleta de pines hembra 1 × 20, paso 2,54 mm** — **pedir 2** (para la Black Pill)
* **Regleta de pines hembra 1 × 22, paso 2,54 mm** — **pedir 2** (para la ESP32-S3)

  * Alternativa para las dos anteriores: **4 regletas hembra 1 × 40** y cortarlas. Al cortar una regleta hembra se pierde un pin.

## Cables y conexión al brazo

* **Cable 14 AWG** — **pedir 1 m rojo y 1 m negro** (la placa usa unos 15 cm de cada uno; el resto sirve para la fuente de 6 V)

  * Alternativa: cable 12 AWG para la fuente. En la placa, si el 14 AWG no entra en el agujero, quítale unos hilos.
* **Cable 18 AWG** — **pedir 1 m rojo y 1 m negro** (para la entrada de 5 V)
* **Alambre de 20–22 AWG** — **pedir 1 m** (usa unos 5 cm para el puente WG1)

  * Alternativa: una pata cortada de una resistencia.
* **Cables Dupont hembra-hembra de 20 cm** — **pedir 1 paquete de 40** (para TCS34725, HC-SR04 y consola)
* **Extensión de servo de 30 cm** — **pedir 8** (usa 7)

  * El largo final lo define robótica.
* **Tornillo M3 × 10 mm con separador (standoff) M3 de 10 mm y tuerca** — **pedir 4 de cada uno** (usa 3)

## Fabricación

* **Baquelita de una cara de 10 × 15 cm** — **pedir 3** (usa 1; el planchado puede fallar)

  * Alternativa: placa de fibra de vidrio (FR4) de una cara del mismo tamaño. Es mejor, aunque más cara.
  * También sirve una de 15 × 15 o de 20 × 10 cm, y se corta.
* **Papel couché brillante tamaño carta** (para impresora láser) — **pedir 5 hojas**

  * Alternativa: papel transfer amarillo para PCB, o páginas de revista brillante.
* **Impresión láser** — la de inyección de tinta no sirve.

  * Imprimir 2 o 3 copias del cobre en la misma hoja para tener repuesto.
* **Percloruro férrico** — **pedir 500 mL líquido o 250 g en polvo**

  * Alternativa: persulfato de sodio. Es más limpio, pero hay que calentarlo.
* **Recipiente plástico plano** (no metálico) — 1
* **Guantes de nitrilo** — 2 pares
* **Esponja abrasiva fina (Scotch-Brite) o lana de acero 000** — 1
* **Alcohol isopropílico** — 1 frasco pequeño
* **Acetona** — 1 frasco pequeño
* **Marcador permanente de punta extrafina** (Sharpie Ultra Fine) — 1, para retocar pistas

## Taladrado y soldadura

* **Broca de 1,0 mm** — **pedir 4** (se parten; son 139 agujeros)

  * Alternativa: broca de 0,9 mm.
* **Broca de 1,2 mm** — **pedir 2** (6 agujeros: diodos y WG1)

  * Alternativa: broca de 1,1 mm.
* **Broca de 1,6 mm** — **pedir 2** (8 agujeros: borneras y cables 14 AWG)

  * Alternativa: broca de 1,5 mm.
* **Broca de 3,0 mm** — **pedir 1** (3 agujeros para los tornillos M3)

  * Alternativa: broca de 3,2 mm.
* **Estaño de 0,8 mm con alma de flux** — 1 rollo pequeño, si no tienes
* **Malla desoldadora** — 1
* **Flux en pasta o lápiz** — 1 (opcional)

## Lo que ya tienes (no comprar)

* Black Pill STM32F411.
* ESP32-S3 N16R8.
* Sensor TCS34725.
* Sensor HC-SR04.
* Buck de 5 V y buck de 6 V.
* Cautín.
* Multímetro.
* Minitaladro.

