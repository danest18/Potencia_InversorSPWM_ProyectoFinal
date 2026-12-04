# Inversor SPWM de 20 kHz con filtro LC y bootstrap recalculado

## Abrir y simular

Abrir `Inversor_SPWM_20kHz_LC.asc` y pulsar Run en LTspice. Los dos archivos de símbolos `.asy` y los dos modelos `.lib` deben permanecer en esta carpeta. El esquema anterior de 10 kHz está conservado en su carpeta original.

Se mantienen el bus de ±30 V (60 V diferencial), la carga de 10 Ω, la senoide de 60 Hz, MI=0,8, los cuatro IRF530 y los modelos UCC21520 originales. Cambios: FC=20k; alimentación de drivers de 10 a 12 V; C7_A/C7_B de 100 a 2,2 µF; C8_A/C8_B de 10 a 22 µF; resistencias externas de compuerta de 10 a 2,2 Ω; incorporación del filtro LC diferencial. El comparador sigue siendo ideal.

## 1. Cálculo del filtro de salida

La salida es flotante: SW_A → LF_A → OUTP y SW_B → LF_B → OUTN. CF y RLOAD están en paralelo entre OUTP y OUTN. **No conectar CF ni la carga a tierra.** Los inductores son independientes; no se ha modelado acoplamiento magnético.

Datos: R=10 Ω, fs=20 000 Hz, f1=60 Hz, Vdc=60 V. Se busca un filtro de segundo orden con frecuencia natural del orden de 1 kHz y amortiguamiento Butterworth con esta carga.

Para componentes ideales, con LΣ=LF_A+LF_B:

H(s)=1/[LΣ·C·s²+(LΣ/R)·s+1]

f0=1/[2π√(LΣ·C)], Q=R√(C/LΣ), ζ=1/(2Q).

Al elegir C=10 µF y Q=1/√2:

LΣ=R²·C/Q²=2 mH → **LF_A=LF_B=1 mH**.

f0=1125,4 Hz; Q=0,7071; ζ=0,7071. En este caso ideal, f0 coincide con el corte de −3 dB. A 60 Hz, |H|≈0,999996 (−0,000035 dB), con unos −4,32° de fase. A 20 kHz, |H|≈0,003166: **−49,99 dB** respecto de la entrada del filtro.

Para SPWM bipolar, el máximo rizado aproximado de corriente ocurre cerca de D=0,5:

ΔIL,pp,max≈Vdc/(2·fs·LΣ)=0,75 A.

ΔVC,pp≈ΔIL,pp/(8·fs·C)=0,469 V (componente de conmutación estimada; no es el pico a pico de la senoide). La ESR añade aproximadamente ESR·ΔIL≈22,5 mV con ESR=0,03 Ω. La corriente HF triangular máxima estimada del capacitor es ΔIL/(2√3)≈0,217 A RMS, además de su componente a 60 Hz.

La fundamental ideal antes de pérdidas tiene V1,pico=MI·Vdc=48 V, V1,RMS=33,94 V, I1,RMS=3,394 A y P=115,2 W en 10 Ω. I1,pico+ΔIL,pp/2≈5,175 A.

En la simulación se incluyen **0,1 Ω de resistencia serie por inductor** y **0,03 Ω de ESR en CF**. Son supuestos de diseño, no valores medidos de piezas reales. Las pérdidas de los MOSFET, el tiempo muerto y las resistencias serie reducen la tensión de salida. Este filtro está dimensionado para 10 Ω; con otra carga cambia el amortiguamiento.

Orientación para componentes físicos: inductores de 1 mH con corriente RMS ≥4 A y saturación ≥7 A; capacitor de salida de 10 µF no polarizado, preferiblemente película, ≥100 V y capacidad de corriente de rizado comprobada a 20 kHz (objetivo ≥0,3 A RMS). La simulación no incluye saturación del núcleo, pérdidas de núcleo, ESL ni calentamiento.

## 2. Cálculo del bootstrap a 20 kHz

T=1/fs=50 µs. Con MI=0,8: Dmax=(1+MI)/2=0,9; Ton,max=45 µs y Toff,min=5 µs antes del tiempo muerto. Cada rama necesita su propio capacitor entre VDDA y VSSA.

Se usa el método de balance de carga del [UCC21520, secciones 9.2.2.7.2–9.2.2.7.3](https://www.ti.com/lit/ds/symlink/ucc21520.pdf), incluyendo además la descarga por RGS=10 kΩ. La hoja de datos del [IRF530 de Vishay](https://www.vishay.com/docs/91019/irf530.pdf) especifica Qg máximo de 26 nC en sus condiciones de prueba a VGS=10 V. Para este cálculo a 12 V se adopta **Qg,diseño=50 nC** como reserva de diseño; no es un nuevo máximo garantizado del fabricante.

- IQ,max=2,5 mA, según la hoja de datos UCC21520 consultada.
- IRGS≤12 V/10 kΩ=1,2 mA durante Ton.
- Ireserva=0,5 mA: margen asumido para consumo dinámico adicional y fugas.
- Se contabiliza IQ e Ireserva durante el período completo, de forma conservadora.

Qtotal≈Qg,diseño+(IQ,max+Ireserva)·T+IRGS·Ton,max

Qtotal≈50 nC+3 mA·50 µs+1,2 mA·45 µs=254 nC.

Con caída admisible ΔVboot=0,25 V:

Cboot,min=Qtotal/ΔVboot=1,016 µF efectivos.

**Selección: 2,2 µF por rama, cerámico X7R, preferiblemente 50 V**, comprobando que la capacitancia efectiva a su tensión de trabajo sea ≥1,1 µF. La caída de carga calculada es 0,115 V con 2,2 µF o 0,231 V si el valor efectivo se reduce a la mitad. La simulación nominal emplea 2,2 µF y ESR=20 mΩ; no aplica automáticamente esa reducción por polarización.

Se conserva Rboot=2,2 Ω y el diodo MUR460. Rboot·Cboot=4,84 µs, comparable al intervalo mínimo de recarga: no se presupone una carga completa en cada pulso. La corriente media necesaria durante un intervalo de recarga de aproximadamente 4,8 µs es del orden de 254 nC/4,8 µs=53 mA, con unos 0,116 V de caída media en Rboot. La forma de onda simulada verifica la recarga periódica.

Se aumenta VDRV a **12 V** para compensar la caída del diodo, la resistencia de recarga y el rizado. C8_A/C8_B pasan a **22 µF**, diez veces Cboot, como reserva local de alimentación de cada driver; se mantiene el desacoplo lógico de 100 nF. MI se mantiene en 0,8 para asegurar intervalos de recarga.

## 3. Resultados de LTspice

Análisis `.tran 0 60m 0 500n uic`, con arranque desde capacitores descargados. Evaluación numérica entre 26,6667 y 60 ms (dos ciclos de 60 Hz). La ejecución terminó a los 60 ms.

| Magnitud | Resultado |
|---|---:|
| Salida filtrada RMS | 32.297 V |
| Fundamental de 60 Hz RMS | 32.296 V |
| THD de armónicos 2 a 40 | 0.528 % |
| Corriente RMS de carga | 3.230 A |
| Potencia en la carga de 10 Ω | 104.31 W |
| Extremos de corriente en LF_A | -4.722 / 4.724 A |
| Corriente RMS en CF | 0.198 A |
| Bootstrap A, mínimo–máximo | 11.069–11.793 V |
| Bootstrap B, mínimo–máximo | 11.070–11.793 V |

La THD indicada mide armónicos de baja frecuencia hasta 2,4 kHz y **no incluye la banda de conmutación de 20 kHz**. El tiempo acumulado de muestras con ambas VGS de una misma rama por encima de 3 V es A=0 s y B=0 s, en la ventana evaluada. Se redujeron las resistencias de compuerta a 2,2 Ω tras observar picos Miller con 10 Ω al añadir la carga inductiva. Este criterio de VGS es una comprobación del modelo, no una medición directa de corriente de cortocircuito del bus. El macromodelo TI original es de 2016 y no modela todos los límites de temperatura y tolerancia de un montaje físico; LTspice emite sus avisos habituales sobre MOSFET internos, pero completa el análisis.

## 4. Gráficas y archivos

- `Inversor_SPWM_20kHz_LC.plt`: salida filtrada comparada con la referencia ideal, corrientes de carga/inductor y tensión de ambos bootstrap.
- `Detalle_20kHz.plt`: seno/triangular, PWM complementarias, salida antes/después del filtro y las cuatro VGS; ventana de 250 µs.
- Para cambiar de vista: ventana de ondas → Plot Settings → Open Plot Settings File. Ctrl+Space vuelve a cargar la vista guardada.
- Medir la salida como **V(OUTP,OUTN)**. V(SW_A,SW_B) es la salida pulsada anterior al filtro.
- `verificacion_20kHz.json`: resultados completos; `ondas_salida.csv`: muestras de salida y señales auxiliares; `.log`: medidas y Fourier de LTspice.
- El ZIP contiene circuito, modelos, vistas, cálculos y resultados numéricos. El archivo `.raw` permanece en la carpeta de trabajo de la simulación y se regenera con Run.
