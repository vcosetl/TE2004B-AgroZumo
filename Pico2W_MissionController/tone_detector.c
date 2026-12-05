/* tone_detector.c - Detector de tonos de 1000 / 1500 Hz para el Mission Controller.
 *
 * Cadena: ADC (8 kHz, temporizado por hardware) -> DMA ping-pong continuo
 *         -> bloque de GOERTZEL_N muestras -> banco IIR (una rama por tono)
 *         -> Goertzel por tono -> umbral relativo al silencio -> dominancia de energia
 *         -> CONFIRM_WINDOWS ventanas consecutivas -> evento.
 *
 * Por que la adquisicion es continua:
 *   El IIR conserva su estado de una muestra a la siguiente. Si el ADC se detiene entre
 *   bloques (como en la version anterior), se pierden muestras y el filtro ve un salto en
 *   la senal, lo que genera transitorios en cada bloque. Por eso se usan dos buffers con
 *   dos canales DMA encadenados: mientras se procesa un bloque, el otro se esta llenando.
 *
 * Detalles de la implementacion (todo sin bloquear el lazo principal):
 *   - Cada canal escribe en su buffer con "ring" de direccion de escritura, de modo que al
 *     terminar vuelve solo al inicio del buffer. No hace falta re-armar los canales y, aun
 *     si el procesamiento se atrasa, el DMA nunca escribe fuera de los buffers.
 *   - Una IRQ (DMA_IRQ_1, compartida) solo cuenta bloques completos. Si al procesar hay mas
 *     de un bloque pendiente, se perdieron muestras (overrun): se reinicia el estado del
 *     filtro y se descartan FILTER_WARMUP_BLOCKS bloques antes de volver a decidir.
 *   - La calibracion del ruido se hace CON el filtro activo, porque el umbral depende de el.
 */
#include "tone_detector.h"
#include "config.h"
#include "goertzel.h"
#include "iir_filter.h"

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/clocks.h"
#include "hardware/structs/adc.h"

/* ADC0 = GP26 */
#define ADC_GPIO       26
#define ADC_INPUT      0

#define ADC_MID        2048.0      /* mitad de escala del ADC de 12 bits */

/* IRQ de DMA usada por el detector. Se usa la 1 y como manejador compartido para no
 * interferir con otros usuarios de DMA (p. ej., el driver del CYW43). */
#define TONE_DMA_IRQ_INDEX 1
#define TONE_DMA_IRQ       DMA_IRQ_1

/* Ring de escritura: cada buffer ocupa GOERTZEL_N * 2 bytes = 2^RING_BITS bytes. */
#define RING_BITS      9
_Static_assert((GOERTZEL_N * 2) == (1 << RING_BITS),
               "RING_BITS debe cumplir 2^RING_BITS = GOERTZEL_N * 2 bytes");

/* Dos buffers consecutivos; cada uno alineado a su tamano (requisito del ring del DMA). */
static uint16_t stream_buf[2][GOERTZEL_N]
    __attribute__((aligned(GOERTZEL_N * 2 * 2)));

static int dma_ch[2] = { -1, -1 };

static volatile uint32_t blocks_done = 0;   /* bloques completados por el DMA (IRQ)   */
static uint32_t blocks_processed = 0;       /* bloques ya consumidos por el detector  */
static uint32_t overrun_count = 0;
static int warmup_left = 0;                 /* bloques que solo calientan el filtro   */

static bool initialized = false;
static bool ready = false;

static goertzel_t detectors[NUM_TONES];

static const double tone_freqs[NUM_TONES] = TONE_FREQS_INIT;

static double noise_floor[NUM_TONES] = {0.0, 0.0};
static double thresholds[NUM_TONES] = {THRESH_MIN, THRESH_MIN};

static int calibration_blocks = 0;

static int candidate_tone = 0;
static int candidate_streak = 0;

static int last_emitted_tone = 0;
static int pending_event = 0;

static uint32_t max_proc_us = 0;            /* peor tiempo de proceso de un bloque */


/* ---------------------------------------------------------
 * IRQ del DMA: solo cuenta bloques terminados.
 * --------------------------------------------------------- */
static void dma_block_irq(void)
{
    for (int k = 0; k < 2; k++) {
        if (dma_irqn_get_channel_status(TONE_DMA_IRQ_INDEX, dma_ch[k])) {
            dma_irqn_acknowledge_channel(TONE_DMA_IRQ_INDEX, dma_ch[k]);
            blocks_done++;
        }
    }
}


/* ---------------------------------------------------------
 * Configura un canal DMA ADC -> buffer, encadenado al otro.
 * --------------------------------------------------------- */
static void dma_setup_channel(int ch, int chain_to, uint16_t *dst)
{
    dma_channel_config cfg = dma_channel_get_default_config(ch);

    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_ring(&cfg, true, RING_BITS);   /* la escritura vuelve al inicio */
    channel_config_set_dreq(&cfg, DREQ_ADC);
    channel_config_set_chain_to(&cfg, chain_to);

    dma_channel_configure(ch, &cfg, dst, &adc_hw->fifo, GOERTZEL_N, false);
}


/* ---------------------------------------------------------
 * Reinicia el estado del filtro y descarta bloques de
 * calentamiento. Tambien reinicia la racha de deteccion.
 * --------------------------------------------------------- */
static void restart_filter(void)
{
#if TONE_USE_IIR
    iir_filter_reset();
    warmup_left = FILTER_WARMUP_BLOCKS;
#else
    warmup_left = 0;
#endif
    candidate_tone = 0;
    candidate_streak = 0;
}


/* ---------------------------------------------------------
 * Arranca el flujo continuo: canal 0 -> buffer 0, al terminar
 * encadena al canal 1 -> buffer 1, y viceversa, sin fin.
 * --------------------------------------------------------- */
static void stream_start(void)
{
    adc_run(false);
    dma_channel_abort(dma_ch[0]);
    dma_channel_abort(dma_ch[1]);
    adc_fifo_drain();

    dma_setup_channel(dma_ch[0], dma_ch[1], stream_buf[0]);
    dma_setup_channel(dma_ch[1], dma_ch[0], stream_buf[1]);

    dma_irqn_acknowledge_channel(TONE_DMA_IRQ_INDEX, dma_ch[0]);
    dma_irqn_acknowledge_channel(TONE_DMA_IRQ_INDEX, dma_ch[1]);

    blocks_done = 0;
    blocks_processed = 0;
    restart_filter();

    dma_start_channel_mask(1u << dma_ch[0]);
    adc_run(true);
}


/* ---------------------------------------------------------
 * Pasa un bloque por el filtro sin analizarlo.
 * --------------------------------------------------------- */
static void warmup_block(const uint16_t *buf)
{
#if TONE_USE_IIR
    double y[NUM_TONES];

    for (int i = 0; i < GOERTZEL_N; i++) {
        iir_filter_process(((double)buf[i] - ADC_MID) / ADC_MID, y);
    }
#else
    (void)buf;
#endif
}


/* ---------------------------------------------------------
 * Procesa un bloque completo: filtro IIR + dos Goertzel.
 *
 * Con IIR se resta un offset fijo (mitad de escala): el
 * pasa-banda tiene ganancia nula en DC y su estado continua
 * de un bloque al siguiente, asi que restar la media de cada
 * bloque romperia esa continuidad.
 * Sin IIR se resta la media del bloque (comportamiento original).
 * --------------------------------------------------------- */
static void analyze_block(const uint16_t *buf,
                          double amplitudes[NUM_TONES],
                          double powers[NUM_TONES])
{
#if TONE_USE_IIR
    const double offset = ADC_MID;
#else
    uint32_t sum = 0;

    for (int i = 0; i < GOERTZEL_N; i++) {
        sum += buf[i];
    }

    const double offset = (double)sum / GOERTZEL_N;
#endif

    /* Reiniciar Goertzel antes de procesar el bloque */
    for (int i = 0; i < NUM_TONES; i++) {
        goertzel_reset(&detectors[i]);
    }

    for (int i = 0; i < GOERTZEL_N; i++) {
        double x = ((double)buf[i] - offset) / ADC_MID;
        double y[NUM_TONES];

#if TONE_USE_IIR
        iir_filter_process(x, y);          /* y[j] = salida de la rama del tono j */
#else
        for (int j = 0; j < NUM_TONES; j++) {
            y[j] = x;
        }
#endif

        for (int j = 0; j < NUM_TONES; j++) {
            goertzel_feed(&detectors[j], y[j]);
        }
    }

    for (int i = 0; i < NUM_TONES; i++) {
        powers[i] = goertzel_power(&detectors[i]);
        amplitudes[i] = goertzel_amplitude(&detectors[i]);
    }
}


/* ---------------------------------------------------------
 * Calibracion incremental del ruido ambiental.
 * --------------------------------------------------------- */
static void calibrate_block(const double amplitudes[NUM_TONES])
{
    for (int i = 0; i < NUM_TONES; i++) {
        if (amplitudes[i] > noise_floor[i]) {
            noise_floor[i] = amplitudes[i];
        }
    }

    calibration_blocks++;

    if (calibration_blocks >= CALIB_BLOCKS) {

        for (int i = 0; i < NUM_TONES; i++) {
            thresholds[i] = noise_floor[i] * THRESH_MARGIN;

            if (thresholds[i] < THRESH_MIN) {
                thresholds[i] = THRESH_MIN;
            }
        }

        ready = true;

        candidate_tone = 0;
        candidate_streak = 0;

        last_emitted_tone = 0;
        pending_event = 0;

        printf("\n[TONE] Calibracion terminada\n");

        printf("[TONE] Ruido 1000 Hz: %.6f | Umbral: %.6f\n",
               noise_floor[0], thresholds[0]);

        printf("[TONE] Ruido 1500 Hz: %.6f | Umbral: %.6f\n",
               noise_floor[1], thresholds[1]);

        printf("[TONE] Peor tiempo de proceso por bloque: %lu us (limite %d us)\n",
               (unsigned long)max_proc_us, GOERTZEL_N * 1000000 / FS_HZ);
    }
}


/* ---------------------------------------------------------
 * Determina si un bloque contiene un tono valido.
 *
 * Devuelve:
 *   1 = 1000 Hz
 *   2 = 1500 Hz
 *   0 = silencio o deteccion no valida
 * --------------------------------------------------------- */
static int classify_block(const double amplitudes[NUM_TONES],
                          const double powers[NUM_TONES])
{
    int winner = (powers[1] > powers[0]) ? 1 : 0;
    int loser = 1 - winner;

    /* Debe superar el umbral de amplitud */
    if (amplitudes[winner] < thresholds[winner]) {
        return 0;
    }

    /* Debe dominar energeticamente al otro tono */
    if (powers[winner] < powers[loser] * DOMINANCE_ENERGY) {
        return 0;
    }

    return winner + 1;
}


/* ---------------------------------------------------------
 * Confirma tonos consecutivos y genera eventos.
 * --------------------------------------------------------- */
static void process_detection(int detected_tone)
{
    if (detected_tone == 0) {
        candidate_tone = 0;
        candidate_streak = 0;
        return;
    }

    if (detected_tone == candidate_tone) {
        candidate_streak++;
    } else {
        candidate_tone = detected_tone;
        candidate_streak = 1;
    }

    if (candidate_streak >= CONFIRM_WINDOWS) {

        /*
         * Solo generar un evento cuando cambia el tono
         * confirmado. Mantener un tono no genera eventos
         * repetidos.
         */
        if (detected_tone != last_emitted_tone) {

            if (pending_event == 0) {
                pending_event = detected_tone;
            }

            last_emitted_tone = detected_tone;
        }

        /*
         * Reiniciar la racha para evitar que el contador
         * crezca indefinidamente.
         */
        candidate_streak = CONFIRM_WINDOWS;
    }
}


/* ---------------------------------------------------------
 * API publica
 * --------------------------------------------------------- */
void tone_detector_init(void)
{
    initialized = false;
    ready = false;

    calibration_blocks = 0;

    candidate_tone = 0;
    candidate_streak = 0;

    last_emitted_tone = 0;
    pending_event = 0;

    overrun_count = 0;
    max_proc_us = 0;

    for (int i = 0; i < NUM_TONES; i++) {
        noise_floor[i] = 0.0;
        thresholds[i] = THRESH_MIN;

        goertzel_init(
            &detectors[i],
            tone_freqs[i],
            FS_HZ,
            GOERTZEL_N
        );
    }

    /* Configuracion del ADC */
    adc_init();

    adc_gpio_init(ADC_GPIO);
    adc_select_input(ADC_INPUT);

    adc_fifo_setup(
        true,   /* Habilitar FIFO */
        true,   /* Habilitar DREQ */
        1,      /* DREQ cuando hay al menos una muestra */
        false,  /* No introducir errores en FIFO */
        false   /* Mantener muestras de 16 bits */
    );

    /* Periodo entre conversiones = (1 + div) ciclos del reloj real del ADC (48 MHz). */
    adc_set_clkdiv((float)clock_get_hz(clk_adc) / (float)FS_HZ - 1.0f);

    /* Dos canales DMA encadenados + IRQ que cuenta bloques */
    dma_ch[0] = dma_claim_unused_channel(true);
    dma_ch[1] = dma_claim_unused_channel(true);

    irq_add_shared_handler(TONE_DMA_IRQ, dma_block_irq,
                           PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
    dma_irqn_set_channel_enabled(TONE_DMA_IRQ_INDEX, dma_ch[0], true);
    dma_irqn_set_channel_enabled(TONE_DMA_IRQ_INDEX, dma_ch[1], true);
    irq_set_enabled(TONE_DMA_IRQ, true);

    initialized = true;

    printf("[TONE] Detector inicializado\n");
#if TONE_USE_IIR
    printf("[TONE] Filtro previo: %s\n", iir_filter_name());
#else
    printf("[TONE] Filtro previo: ninguno\n");
#endif
    printf("[TONE] Calibrando ruido ambiental...\n");

    stream_start();
}


void tone_detector_update(void)
{
    if (!initialized) {
        return;
    }

    uint32_t done = blocks_done;

    /* No hay bloque nuevo: no bloquear el programa */
    if (done == blocks_processed) {
        return;
    }

    /* Mas de un bloque pendiente: se perdieron muestras y el
     * estado del filtro ya no corresponde a la senal. Se procesa
     * el ultimo bloque completo y se vuelve a calentar el filtro. */
    if (done - blocks_processed > 1) {
        overrun_count++;
        printf("[TONE] OVERRUN #%lu (%lu bloques perdidos); reiniciando filtro\n",
               (unsigned long)overrun_count,
               (unsigned long)(done - blocks_processed - 1));
        blocks_processed = done - 1;
        restart_filter();
    }

    const uint16_t *buf = stream_buf[blocks_processed & 1u];

    uint64_t t0 = time_us_64();

    if (warmup_left > 0) {
        warmup_block(buf);
        warmup_left--;
    } else {
        double amplitudes[NUM_TONES];
        double powers[NUM_TONES];

        analyze_block(buf, amplitudes, powers);

#if TONE_DEBUG
        printf("[TONE] A1000=%.4f A1500=%.4f\n", amplitudes[0], amplitudes[1]);
#endif

        if (!ready) {
            calibrate_block(amplitudes);
        } else {
            int detected = classify_block(amplitudes, powers);
            process_detection(detected);
        }
    }

    uint32_t dt = (uint32_t)(time_us_64() - t0);
    if (dt > max_proc_us) {
        max_proc_us = dt;
    }

    blocks_processed++;
}


int tone_detector_get_event(void)
{
    int event = pending_event;

    pending_event = 0;

    return event;
}


bool tone_detector_is_ready(void)
{
    return ready;
}

void tone_detector_rearm(void)
{
    // Reiniciar el estado lógico de detección.
    // El flujo de muestras y el estado del IIR siguen corriendo:
    // no hace falta recalentar el filtro ni recalibrar.
    candidate_tone = 0;
    candidate_streak = 0;

    last_emitted_tone = 0;
    pending_event = 0;

    printf("[TONE] Detector rearmado. Waiting for new tone.\n");
}
