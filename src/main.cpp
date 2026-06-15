/*
 * Standalone PSoC1 Programmer - Autonomous State Machine
 *
 * Target MCU : ATmega328P (Arduino Uno / Nano)
 * Target chip: CY8C24423A (ISSP protocol, 5 V supply)
 *
 * Pin mapping (all on PORTB, matching original hardware layout)
 *   PB0  (D8)  - SCLK
 *   PB3  (D11) - XRES
 *   PB4  (D12) - SDATA
 *   PB5  (D13) - LED  (onboard Arduino LED)
 *
 * State machine
 *   0 Init    - configure pins
 *   1 Poll    - enter programming mode, read Silicon ID
 *   2 Erase   - bulk erase target flash
 *   3 Program - write PROGMEM payload block-by-block
 *   4 Validate- read back and compare every byte
 *   5 Fail    - LED blinks at 2 Hz; wait for target removal
 *   6 Success - LED solid ON;      wait for target removal
 */

#include <Arduino.h>
#include <avr/io.h>
#include <avr/pgmspace.h>

#include "devices.h"
#include "../payload.h"

/* -----------------------------------------------------------------------
 *  Pin definitions  (PORTB bit masks)
 * --------------------------------------------------------------------- */
#define SCL_PIN  BIT0   // PB0  D8
#define RES_PIN  BIT3   // PB3  D11
#define SDA_PIN  BIT4   // PB4  D12
#define LED_PIN  BIT5   // PB5  D13

/* Short busy-wait inserted between clock edges – keeps timing safe at 16 MHz */
#define DELAY  { volatile uint16_t _d; for(_d=0;_d<2;_d++); }

/* Clock helpers */
#define _CLK1  { PORTB |=  SCL_PIN; DELAY; }
#define _CLK0  { PORTB &= ~SCL_PIN; DELAY; }

/* -----------------------------------------------------------------------
 *  Target identification
 *  CY8C24423A Silicon ID = 0x0034  (from devices.h: dev_CY8C24423A == 52 == 0x34)
 * --------------------------------------------------------------------- */
#define TARGET_ID  ((uint16_t)dev_CY8C24423A)

/* Total flash blocks for the CY8C24423A  (4 KB flash / 64 bytes per block) */
#define TOTAL_BLOCKS  64u

/* -----------------------------------------------------------------------
 *  Global scratch buffers
 * --------------------------------------------------------------------- */
static uint8_t  ram_blk[64];          // one flash block held in SRAM
static uint16_t g_dev_id = 0;         // detected Silicon ID

/* -----------------------------------------------------------------------
 *  State machine state variable
 * --------------------------------------------------------------------- */
typedef enum {
    STATE_INIT    = 0,
    STATE_POLL    = 1,
    STATE_ERASE   = 2,
    STATE_PROGRAM = 3,
    STATE_VALIDATE= 4,
    STATE_FAIL    = 5,
    STATE_SUCCESS = 6
} prog_state_t;

static prog_state_t g_state = STATE_INIT;

/* -----------------------------------------------------------------------
 *  ISSP low-level bit-bang helpers
 *  (retained from original; UART calls stripped out)
 * --------------------------------------------------------------------- */

/**
 * Send `len` bits from `data[]`.
 * Bit ordering: MSB-first within each byte, NRZ-like toggling scheme
 * as used by the original psoc1_prog firmware.
 */
static void data_send(const uint8_t *data, uint16_t len)
{
    uint16_t k;
    uint8_t  prev = 0;
    uint8_t  curr = 1;

    DDRB  |= SDA_PIN;          // SDATA → output
    PORTB |= SDA_PIN | LED_PIN;

    for (k = 0; k < len; k++) {
        curr = (data[k / 8] & (BIT7 >> (k % 8))) == 0;

        if (curr != prev) {
            prev = curr;
            PORTB ^= SDA_PIN | SCL_PIN;
        } else {
            PORTB ^= SCL_PIN;
        }
        DELAY;
        PORTB ^= SCL_PIN;      // falling edge
        DELAY;
    }
}


/**
 * Clock in one SDATA "pull" handshake sequence.
 * The target drives SDATA low, then high, then low again.
 * After that the host provides 40 clock cycles.
 */
static void data_pull(void)
{
    PORTB &= ~(LED_PIN | SDA_PIN);
    DDRB  &= ~SDA_PIN;                      // SDATA → input
    while ((PINB & SDA_PIN) != 0);          // wait LOW
    _CLK1; _CLK0;
    while ((PINB & SDA_PIN) == 0);          // wait HIGH
    while ((PINB & SDA_PIN) != 0);          // wait LOW again

    for (uint8_t j = 0; j < 40; j++) {
        _CLK1; _CLK0;
    }
}

/**
 * Read `size` bits from target SDATA into buf[].
 * Bit ordering mirrors data_send (MSB-first per byte).
 */
static void data_read(uint8_t *buf, uint16_t size)
{
    PORTB &= ~(SDA_PIN | LED_PIN);
    DDRB  &= ~SDA_PIN;                      // SDATA → input
    _CLK1; _CLK0;

    for (uint16_t k = 0; k < size; k++) {
        _CLK1; _CLK0;
        if (k % 8 == 0) buf[k / 8] = 0;
        if ((PINB & SDA_PIN) != 0)
            buf[k / 8] |= (BIT7 >> (k % 8));
    }
    _CLK1; _CLK0;
}

/**
 * Read a single byte from the target's internal register `cmd`.
 */
static uint8_t read_byte(uint8_t cmd)
{
    uint8_t buf[2];
    buf[0] = 0b10100000 | (cmd >> 3);
    buf[1] = cmd << 5;
    data_send(buf, 11);
    data_read(&buf[1], 8);
    data_send(buf, 1);          // send 1 trailing bit
    return buf[1];
}

/* -----------------------------------------------------------------------
 *  ISSP higher-level operations
 * --------------------------------------------------------------------- */

/** Hardware reset of target via XRES pin. */
static void reset_device(void)
{
    PORTB |=  RES_PIN;
    for (volatile uint16_t i = 0; i < 500; i++);
    PORTB &= ~RES_PIN;
}

/**
 * Enter ISSP programming mode and send all three init sequences.
 * Uses 5 V variant of init3.
 */
static void issp_enter_programming_mode(void)
{
    DDRB  |= SCL_PIN | SDA_PIN | LED_PIN | RES_PIN;
    PORTB &= ~(SCL_PIN | SDA_PIN | LED_PIN | RES_PIN);
    reset_device();
    data_send(init1,    init1_len);
    data_pull();
    data_send(init2,    init2_len);
    data_pull();
    data_send(init3_5V, init3_5V_len);
}

/**
 * Read the 16-bit Silicon ID from the connected target.
 * Returns 0 on communication error (no target present).
 */
static uint16_t issp_read_silicon_id(void)
{
    data_send(id_setup, id_setup_len);
    data_pull();
    uint16_t result  = (uint16_t)read_byte(0b11111000) << 8;
    result          |=            read_byte(0b11111001);
    return result;
}

/** Issue ISSP bulk-erase command. */
static void issp_bulk_erase(void)
{
    data_send(bulk_erase, bulk_erase_len);
    data_pull();
}

/**
 * Write one 64-byte block from SRAM (ram_blk) to target block `block_num`.
 * Uses program_block_0 sequence (correct for CY8C24x23A family).
 */
static void issp_write_block(uint8_t block_num)
{
    uint8_t payload[3];

    /* Load SRAM buffer into target's RAM register */
    for (uint8_t addr = 0; addr < 64; addr++) {
        uint8_t data = ram_blk[addr];
        payload[0] = 0b10010000 | (addr >> 3);
        payload[1] = (addr << 5) | (data >> 3);
        payload[2] = (data << 5) | 0b00011100;
        data_send(payload, 22);
    }

    /* SET-BLOCK-NUM */
    payload[0] = 0b10011111;
    payload[1] = 0b01000000 | (block_num >> 3);
    payload[2] = 0b00011100 | (block_num << 5);
    data_send(payload, 22);

    /* Program-block command (CY8C24x23A uses program_block_0) */
    data_send(program_block_0, program_block_len);
    data_pull();
}

/**
 * Read one 64-byte block from target block `block_num` into ram_blk[].
 * Offset 0x80 is the standard read-data offset for this family.
 */
static void issp_read_block(uint8_t block_num)
{
    uint8_t payload[3];

    /* SET-BLOCK-NUM */
    payload[0] = 0b10011111;
    payload[1] = 0b01000000 | (block_num >> 3);
    payload[2] = 0b00011100 | (block_num << 5);
    data_send(payload, 22);

    data_send(verify_setup, verify_setup_len);
    data_pull();

    for (uint8_t addr = 0; addr < 64; addr++) {
        ram_blk[addr] = read_byte(addr + 0x80);
    }
}

/* -----------------------------------------------------------------------
 *  LED helpers
 * --------------------------------------------------------------------- */
static inline void led_on(void)  { PORTB |=  LED_PIN; }
static inline void led_off(void) { PORTB &= ~LED_PIN; }

/* -----------------------------------------------------------------------
 *  Disconnect detection
 *  Re-enters programming mode and tries to read the Silicon ID.
 *  Returns true when the target is no longer responding.
 * --------------------------------------------------------------------- */
static bool target_disconnected(void)
{
    issp_enter_programming_mode();
    uint16_t id = issp_read_silicon_id();
    return (id != TARGET_ID);
}

/* -----------------------------------------------------------------------
 *  Arduino setup() – initialise once at power-on
 * --------------------------------------------------------------------- */
void setup(void)
{
    /* Keep all pins as inputs for ~2 s so the Optiboot bootloader's DTR-reset
     * window isn't clobbered by PORTB activity before avrdude can sync.
     * The bootloader exits after ~1 s of silence, then we take over. */
    DDRB  = 0x00;
    PORTB = 0x00;
    delay(2000);

    /* Configure all used pins as outputs; drive everything low initially */
    DDRB  |= SCL_PIN | SDA_PIN | LED_PIN | RES_PIN;
    PORTB &= ~(SCL_PIN | SDA_PIN | LED_PIN | RES_PIN);
    g_state = STATE_INIT;
}

/* -----------------------------------------------------------------------
 *  Arduino loop() – state machine tick
 * --------------------------------------------------------------------- */
void loop(void)
{
    switch (g_state) {

    /* ------------------------------------------------------------------
     *  State 0: INIT
     *  One-shot pin configuration, then go straight to POLL.
     * ------------------------------------------------------------------ */
    case STATE_INIT: {
        DDRB  |= SCL_PIN | SDA_PIN | LED_PIN | RES_PIN;
        PORTB &= ~(SCL_PIN | SDA_PIN | LED_PIN | RES_PIN);
        g_dev_id = 0;
        g_state  = STATE_POLL;
        break;
    }

    /* ------------------------------------------------------------------
     *  State 1: POLL
     *  Assert XRES, run ISSP init, read Silicon ID.
     *  Loop every 500 ms until CY8C24423A is detected.
     * ------------------------------------------------------------------ */
    case STATE_POLL: {
        led_off();
        issp_enter_programming_mode();
        g_dev_id = issp_read_silicon_id();

        if (g_dev_id == TARGET_ID) {
            g_state = STATE_ERASE;
        } else {
            delay(500);
            /* Stay in POLL – try again */
        }
        break;
    }

    /* ------------------------------------------------------------------
     *  State 2: ERASE
     *  Bulk-erase all target flash.
     * ------------------------------------------------------------------ */
    case STATE_ERASE: {
        issp_bulk_erase();
        /* The erase command either worked or it didn't – there is no
         * error-status register to query over ISSP, so we proceed to
         * programming and rely on the verify step to catch any failures. */
        g_state = STATE_PROGRAM;
        break;
    }

    /* ------------------------------------------------------------------
     *  State 3: PROGRAM
     *  Write every block from the PROGMEM payload to the target.
     * ------------------------------------------------------------------ */
    case STATE_PROGRAM: {
        bool ok = true;

        for (uint16_t blk = 0; blk < TOTAL_BLOCKS; blk++) {
            /* Copy 64 bytes from PROGMEM payload into SRAM buffer */
            uint16_t offset = blk * 64u;
            for (uint8_t b = 0; b < 64; b++) {
                ram_blk[b] = pgm_read_byte(&psoc_payload[offset + b]);
            }
            issp_write_block((uint8_t)blk);

            /* Brief blink to show activity */
            if (blk & 1) led_on(); else led_off();
        }

        g_state = ok ? STATE_VALIDATE : STATE_FAIL;
        break;
    }

    /* ------------------------------------------------------------------
     *  State 4: VALIDATE
     *  Read each block back from the target and compare byte-by-byte
     *  against the PROGMEM source array.
     * ------------------------------------------------------------------ */
    case STATE_VALIDATE: {
        bool match = true;

        for (uint16_t blk = 0; blk < TOTAL_BLOCKS && match; blk++) {
            issp_read_block((uint8_t)blk);

            uint16_t offset = blk * 64u;
            for (uint8_t b = 0; b < 64; b++) {
                uint8_t expected = pgm_read_byte(&psoc_payload[offset + b]);
                if (ram_blk[b] != expected) {
                    match = false;
                    break;
                }
            }
        }

        g_state = match ? STATE_SUCCESS : STATE_FAIL;
        break;
    }

    /* ------------------------------------------------------------------
     *  State 5: FAIL
     *  Blink LED at 2 Hz (250 ms on / 250 ms off).
     *  Return to POLL once the target is physically removed.
     * ------------------------------------------------------------------ */
    case STATE_FAIL: {
        led_on();
        delay(250);
        led_off();
        delay(250);

        if (target_disconnected()) {
            g_state = STATE_POLL;
        }
        break;
    }

    /* ------------------------------------------------------------------
     *  State 6: SUCCESS
     *  LED stays solid on.
     *  Return to POLL once the target is physically removed.
     * ------------------------------------------------------------------ */
    case STATE_SUCCESS: {
        led_on();
        delay(500);   // poll interval – keeps MCU from hammering the check

        if (target_disconnected()) {
            led_off();
            g_state = STATE_POLL;
        }
        break;
    }

    default:
        g_state = STATE_INIT;
        break;
    }
}
