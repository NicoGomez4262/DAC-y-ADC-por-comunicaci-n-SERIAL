Descripción

Este código implementa un sistema embebido en PIC que adquiere señales analógicas desde un ADC MAX11666, las procesa mediante diferentes filtros digitales (FIR/IIR) y envía las salidas a un DAC MCP4822 en tiempo real.

Incluye:

Máquina de estados configurable por UART: permite cambiar dinámicamente el filtro (FILTRO(#)), la señal de entrada (IN(#)) y el ruteo de señales hacia los dos canales del DAC (DAC(#,sig)).

Filtros FIR implementados:

FIR1: filtro original de orden 12 (13 coeficientes).

FIR2: filtro de orden 14 (15 coeficientes) con coeficientes modificados.

IIR1/IIR2: secciones reservadas para implementar filtros IIR en el futuro (actualmente placeholders).

Señales disponibles para selección/ruteo:

Canal ADC A

Canal ADC B

A+B

|A–B|

A·B escalado

Salida del filtro activo

El sistema inicia con FILTRO=1, IN=1, DAC1=1, DAC2=1, y puede reconfigurarse en ejecución mediante comandos seriales.
