# esp32s3-thermal-bath



El presente proyecto contempla la modernización y puesta en marcha del baño térmico Tamson TV 7000 para el Laboratorio de Masas del CENAME. El propósito fundamental del equipo es acondicionar el fluido utilizado para realizar el Método A1 (Comparación en aire y en líquido), establecido en la recomendación internacional OIML R 111 para la determinación de la densidad de pesas patrón.

Este método se basa en el principio del pesaje hidrostático. La prueba consiste en medir la masa convencional de la pesa en el aire y compararla con su masa aparente al estar sumergida. La diferencia entre ambas mediciones permite calcular la fuerza de empuje que ejerce el líquido sobre la pesa y, en consecuencia, determinar su volumen exacto.

Para que este cálculo volumétrico alcance la alta exactitud requerida (como en el caso de pesas Clase E2), es crítico conocer y controlar la densidad del líquido de referencia (agua destilada o bi-destilada). Dado que la densidad del agua es dependiente de la temperatura, la norma exige que la medición se referencie al estándar internacional de 20°C, punto en el cual el agua presenta una densidad de 998.203 kg/m^3. Por lo tanto, el sistema de control del baño térmico debe ser capaz de garantizar una temperatura exacta y estable, evitando que las variaciones térmicas alteren la densidad del agua e incrementen la incertidumbre del pesaje.



Al modernizar el equipo se actualizará las partes internas de placas de circuito impreso como:  placa distribución de potencia, placa convertidora ADC para el sensor de temperatura y placa de control PID.

Sobre el funcionamiento del equipo se espera tenga una funcionalidad completa con la integración de un sistema de refrigeracion. Por lo cual, el equipo también tendrá integrado un sistema de refrigeración, por medio de uso de un sistema de enfriamiento termoeléctrico peltier.

Sin un sistema de control modernizado que garantice estas condiciones, el Laboratorio de Masas del CENAME no puede asegurar la trazabilidad y exactitud requerida para los patrones de alta precisión del país.





